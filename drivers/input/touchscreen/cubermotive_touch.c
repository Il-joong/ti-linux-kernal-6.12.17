/*
 * Copyright (c) 2016-2022 CuberMotive Co., Ltd. All rights reserved.
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Last updated on 20201215
 */
#include <linux/version.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/slab.h>
#include <linux/hrtimer.h>
#include <linux/unaligned.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/firmware.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/kthread.h>
#ifdef CONFIG_OF
#include <linux/of_gpio.h>
#endif

#if defined(CONFIG_HAS_EARLYSUSPEND)
#include <linux/wakelock.h>
#include <linux/earlysuspend.h>
#include <linux/suspend.h>
#endif
#if defined(CONFIG_PM_RUNTIME)
#include <linux/pm_runtime.h>
#endif

#include <linux/input/mt.h>
#include <linux/input/cubermotive_touch.h>

#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/irq.h>

//----------------------------------------------
/* Driver features */
#define CHARGER_INFO_ENABLE         0   /* get/set charger attach/detach info */
#define I2C_RETRY_COUNT             3   /* I2C Retry Count */
#define XY_CHANGE_ENABLE            0   /* reports exchanged x/y coordinate when the device is rotated clockwise 270 degrees */ 
#define PROBE_WAKEUP_ENABLE         0   /* wake up before TSC probe */
#define PROBE_FAIL_CHECK            0   /* if TSC probe failed, unload device driver */
#define UPGRADE_FW_ENABLE           1   /* f/w upgrade */
#define UPGRADE_FW_ON_BOOT          0   /* f/w upgrade on boot */

#define PINCTRL_ENABLE              0   /* pinctrl funcs are used or not */

/* if enabled, touchscreen will operate as pointer device on Android */
#define TOUCH_DEVICE_TYPE_POINTER   0 

/* for some samsung models, input open/close is called when system is resumed/suspended */
#define INPUT_PM_ENABLE             0
//----------------------------------------------

//----------------------------------------------
/* Debugging Macro */
#define DEBUG_TOUCH         0   /* TSC full log can be displayed */
#define DEBUG_TOUCH_KEY     0   /* TSC key log can be displayed */

#define DBG_TOUCH(fmt, ...) \
    do { if (DEBUG_TOUCH) { \
        printk(KERN_INFO "%s:%d:%s():" fmt, "", __LINE__, __func__, ##__VA_ARGS__); \
    } } while (0)

#define DBG_TOUCH_KEY(fmt, ...) \
    do { if (DEBUG_TOUCH_KEY) { \
        printk(KERN_INFO "%s:%d:%s():" fmt, "", __LINE__, __func__, ##__VA_ARGS__); \
    } } while (0)

#define DBG_PRINT(fmt, ...) \
    do { \
        printk(KERN_NOTICE "%s:%d:%s():" fmt, "", __LINE__, __func__, ##__VA_ARGS__); \
    } while (0)
//----------------------------------------------

#if CHARGER_INFO_ENABLE
enum {
    E_TS_CHARGER_DETACHED = 0,
    E_TS_CHARGER_ATTACHED,
    E_TS_CHARGER_MAX
};

s16 g_chargerInfo = E_TS_CHARGER_DETACHED; 
#endif

enum {
    E_BOOTUP_DELAY_NORMAL,
    E_BOOTUP_DELAY_FAST,
};

s32 g_touchKeycodeBuf[] = {KEY_MENU, KEY_BACK, KEY_POWER};

#if defined(CONFIG_MACH_FORTUNA_CMCC)
extern struct class *sec_class;						/* debugging filesystem for fortuna model */
#endif

#if UPGRADE_FW_ENABLE
/* For CMT024 */
#define EEPROM_PAGE_SIZE_BYTE   (64)
#define EEPROM_PAGE_TOTAL_NUM   (256)
#define EEPROM_TOTAL_SIZE_BYTE  (EEPROM_PAGE_SIZE_BYTE * EEPROM_PAGE_TOTAL_NUM) /* 16384 (16K) */

/* For CMT126 */
#define MAIN_BUFFER_LENGTH      (0x10000)   /* eeprom size 64K */
#define MAIN_BUFFER_TOTAL       (MAIN_BUFFER_LENGTH * 2)
#define PAGE_BUFFER_LENGTH      (128)
#define PAGE_NUM_TOTAL          (MAIN_BUFFER_TOTAL / PAGE_BUFFER_LENGTH); /* 1024 */

#define FW_UPGRADE_RETRY_COUNT  (1)
#define BUSY_CHECK_RETRY_COUNT  (10)
#define TSC_FILE_FW_VER_POS     (0x3FFE)
#define TSC_FLASH_FW_VER_POS    SWAP_16BITS(TSC_FILE_FW_VER_POS)
#define TSC_FW_FILE_NAME        "cubermotive_touch_fw.bin"
#if UPGRADE_FW_ON_BOOT
    #define TSC_FW_ARRAY_NAME       CMT024_FW_V01       /* must be defined in the firmware header file */
    #include "CMT024_FW_V01.h"
#endif /* UPGRADE_FW_ON_BOOT */
#endif

//----------------------------------------------
// function prototype define
//----------------------------------------------
#if defined(CONFIG_HAS_EARLYSUSPEND)
static void	touch_suspend(struct early_suspend *h);
static void	touch_resume(struct early_suspend *h);
#endif

#if PINCTRL_ENABLE 
static int pinctrl_configure(struct touch *ts, bool active);
#endif

#if defined(CONFIG_PM)
static int touch_suspend_pm(struct device *dev);
static int touch_resume_pm(struct device *dev);
#endif

static irqreturn_t touch_irq(s32 irq, void *handle);
static void touch_work_q(struct work_struct *work);
static void touch_key_report(struct touch *ts, u8 button_data);
static void touch_report_protocol_a(struct touch *ts);
static void touch_report_protocol_b(struct touch *ts);
static void touch_event_clear(struct touch *ts);

static void touch_input_close(struct input_dev *input);
static s32 touch_input_open(struct input_dev *input);
static s32 touch_check_functionality(struct touch_pdata *pdata);
static void touch_hw_reset(struct touch *ts, u8 delayMode);
static s32 touch_info_display(struct touch *ts);

u8 cubermotive_ts_id_tracking(struct touch *ts, u8 find_id);
s32 cubermotive_ts_i2c_read(struct i2c_client *client, u8 *cmd, u32 cmd_len, u8 *data, u32 len);
s32 cubermotive_ts_i2c_write(struct i2c_client *client, u8 *cmd, u32 cmd_len, u8 *data, u32 len);
void cubermotive_ts_enable(struct touch *ts);
void cubermotive_ts_disable(struct touch *ts);
s32 cubermotive_ts_early_probe(struct touch *ts);
s32 cubermotive_ts_probe(struct touch *ts);
void cubermotive_ts_work(struct touch *ts);

static s32 touch_init_gpio(struct touch_pdata *pdata);
static s32 touch_init_power(struct touch *ts);
#ifdef CONFIG_OF
static s32 touch_parse_dt(struct device *dev, struct touch_pdata *pdata);
#endif

static s32 touch_power_ctrl(struct touch *ts, s32 onOff, bool log_en);
static void touch_power_onoff(struct touch *ts, s32 onOff);

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 0, 0)
static s32 touch_probe(struct i2c_client *client);
static void touch_remove(struct i2c_client *client);
#elif LINUX_VERSION_CODE >= KERNEL_VERSION(3, 0, 0) 
static s32 touch_probe(struct i2c_client *client, const struct i2c_device_id *client_id);
static void touch_remove(struct i2c_client *client);
#else
static s32 touch_probe(struct i2c_client *client);
static s32 touch_remove(struct device *dev);
#endif

#if UPGRADE_FW_ENABLE
static bool touch_upgrade_getnset16(struct touch *ts, u16 addr, u16 wdata, u16 mask);
static bool touch_upgrade_preparation(struct touch *ts);
static bool touch_upgrade_finish(struct touch *ts);
static bool touch_upgrade_start_sequence(struct touch *ts, EMEM_MODE eMode);
static bool touch_upgrade_end_sequence(struct touch *ts);
static bool touch_upgrade_erase(struct touch *ts, u32 fwSize);
static bool touch_upgrade_program(struct touch *ts, const u8 *fwData, u32 fwSize);
static bool touch_upgrade_check(struct touch *ts, const u8 *fwData, u32 fwSize, bool forcedFlag);
static bool touch_upgrade_fw(struct touch *ts, const u8 *fwData, u32 fwSize); 
static bool touch_upgrade_fw_with_file(struct touch *ts, bool forcedFlag);

static ssize_t touch_upgrade_fw_mgr_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf);
static ssize_t touch_upgrade_fw_mgr_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count);
static ssize_t touch_upgrade_fw_loading_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf);
static ssize_t touch_upgrade_fw_loading_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count);
static ssize_t touch_upgrade_fw_data_show(struct file *data_file, struct kobject *kobj, struct bin_attribute *attributes, char *buf, loff_t pos, size_t count);
static ssize_t touch_upgrade_fw_data_store(struct file *data_file, struct kobject *kobj, struct bin_attribute *attributes, char *buf, loff_t pos, size_t count);

static int touch_upgrade_sysfs_init(void);
static void touch_upgrade_sysfs_exit(void);
#endif

#if CHARGER_INFO_ENABLE
extern struct tsp_callbacks *charger_callbacks; /* for charger event */
void touch_charger_register_callback(void *callback); /* for charger event */
void touch_charger_info_cb(struct tsp_callbacks *cb, bool status);
void touch_charger_info_notify(struct touch *ts);
#endif

#if CHARGER_INFO_ENABLE
void touch_charger_register_callback(void *callback)
{
    charger_callbacks = (struct tsp_callbacks *)callback;
}

void touch_charger_info_cb(struct tsp_callbacks *cb, bool status)
{
    struct touch *ts = container_of(cb, struct touch, callbacks);

    DBG_PRINT("charger_informed (%d)\n", status);
    g_chargerInfo = status ? E_TS_CHARGER_ATTACHED : E_TS_CHARGER_DETACHED;

    if (ts) {
        touch_charger_info_notify(ts);
    }
}

void touch_charger_info_notify(struct touch *ts)
{
    u32 addr = SWAP_32BITS(0x400DB06C);
    u32 data = 0x0303;

    DBG_PRINT("charger_info (%d)\n\n", g_chargerInfo);

    if (g_chargerInfo == E_TS_CHARGER_DETACHED) {
        data = 0x0303;
    } else {
        data = 0x0404;
    }

    ts->pdata->i2c_write(ts->client, (u8 *)&addr, sizeof(addr), (u8 *)&data, sizeof(data));
}
#endif /* End of #if CHARGER_INFO_ENABLE */

//----------------------------------------------
// firmware upgrade functions
//----------------------------------------------
#if UPGRADE_FW_ENABLE
static struct touch *cubermotive_ts = NULL;
static struct kobject *fw_kobj;

struct st_touch_fw_data {
    bool ready;     /* true: data is ready */
    u8 loading:1;   /* 1: start loading, 0: end loading */
    u8* pSrcBuf;    /* buffer for source data */
    u32 srcPos;     /* current position of source data */
};

static struct st_touch_fw_data *gp_stFwData = NULL;

static struct kobj_attribute touch_upgrade_fw_mgr_attrb = 
    __ATTR(touch_upgrade_fw_mgr, (S_IWUSR | S_IRUGO), touch_upgrade_fw_mgr_show, touch_upgrade_fw_mgr_store);

static struct bin_attribute touch_upgrade_fw_data_attr = {
	.attr = {
		.name = "data",
		.mode = (S_IRUGO | S_IWUGO),
	},
	.size = 0,
	.read = touch_upgrade_fw_data_show,
	.write = touch_upgrade_fw_data_store,
};   

static struct kobj_attribute touch_upgrade_fw_loading_attrb = 
    __ATTR(loading, (S_IWUSR | S_IRUGO), touch_upgrade_fw_loading_show, touch_upgrade_fw_loading_store);

static ssize_t touch_upgrade_fw_loading_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
    return sprintf(buf, "%d\r\n", gp_stFwData->loading);
}

static ssize_t touch_upgrade_fw_loading_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)
{
    u8 prev_loading = gp_stFwData->loading;

    DBG_PRINT("parameter(count=%d) is %s\r\n", count, buf);
    if (count >= 1) {
        switch(buf[0]) {
            case '0': /* end loading */ 
                gp_stFwData->loading = 0;
                if (prev_loading == 1) {
                    gp_stFwData->ready = true;
                }
                break;
            case '1': /* start loading */ 
                gp_stFwData->loading = 1;

                /* check if already allocated buffer */
                if (gp_stFwData->pSrcBuf)   kfree(gp_stFwData->pSrcBuf);
                if (!(gp_stFwData->pSrcBuf = kzalloc((size_t)EEPROM_TOTAL_SIZE_BYTE, GFP_KERNEL))) {
                    DBG_PRINT("Failed to allocate memory for fw data.\n");
                    return -ENOMEM;
                }

                /* initialize the member vairables of FwData */
                gp_stFwData->ready = false;
                gp_stFwData->srcPos = 0;
                break;
            default :
                break;
        }
    }

    return count;
}

static ssize_t touch_upgrade_fw_data_show(struct file *data_file, struct kobject *kobj, struct bin_attribute *attributes, char *buf, loff_t pos, size_t count)
{
    /* Nothing to do */
    DBG_PRINT("not supported\n");

    return sprintf(buf, "\r\n");
}

static ssize_t touch_upgrade_fw_data_store(struct file *data_file, struct kobject *kobj, struct bin_attribute *attributes, char *buf, loff_t pos, size_t count)
{
    if ((gp_stFwData == NULL) && (gp_stFwData->loading == 0)) {
        DBG_PRINT("memory for update is not ready!\n");
        return count;
    }

    if (gp_stFwData->pSrcBuf) {
        memcpy(&gp_stFwData->pSrcBuf[gp_stFwData->srcPos], buf, count); 
        gp_stFwData->srcPos += count;
        DBG_PRINT("(%d)bytes of fw data copied from userspace.\n", count);
    } else {
        DBG_PRINT("Error! driver buffer not ready! (%d)\n", count);
    }

    return count;
}

static bool touch_upgrade_getnset16(struct touch *ts, u16 addr, u16 wdata, u16 mask)
{
    u16 cmd = addr;
    u16 rdata = 0;
    u16 data = 0;

    if (ts->pdata->i2c_read(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&rdata, sizeof(rdata)) < 0) {
        DBG_PRINT("I2C read failed cmd(0x%x)\n", cmd);
        return false;
    }

    data = rdata & mask;
    data = data | wdata; 
    //DBG_PRINT("Read(0x%04X)/Write(0x%04X)=>(0x%04X) at (0x%04X)\n", rdata, wdata, data, cmd);
    if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&data, sizeof(data)) < 0) {
        DBG_PRINT("I2C failed with cmd(0x%04X):data(0x%04X)\n", cmd, data);
        return false;
    }

    rdata = 0;
    if (ts->pdata->i2c_read(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&rdata, sizeof(rdata)) < 0) {
        DBG_PRINT("I2C read failed cmd(0x%x)\n", cmd);
        return false;
    }
    //DBG_PRINT("=>Read(0x%04X) at (0x%04X)\n", rdata, cmd);

    return true;
}

static bool touch_upgrade_preparation(struct touch *ts)
{
    u16 cmd = 0;
    u16 wdata = 0;

    /* MCU Reset Hold */
    cmd = REG_ISP_MODE; 
    wdata = MCU_RESET_HOLD;
    touch_upgrade_getnset16(ts, cmd, wdata, MCU_RESET_BITMASK);

    /* WDT Disable */
    cmd = REG_WDT_UNLOCK;
    wdata = WDT_UNLOCK_KEY;
    if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&wdata, sizeof(wdata)) < 0) {
        DBG_PRINT("I2C failed with cmd(0x%04X):wdata(0x%04X)\n", cmd, wdata);
        return false;
    }
    cmd = REG_WDT_ENABLE;
    wdata = WDT_DISABLE;
    if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&wdata, sizeof(wdata)) < 0) {
        DBG_PRINT("I2C failed with cmd(0x%04X):wdata(0x%04X)\n", cmd, wdata);
        return false;
    }

    return true;
}

static bool touch_upgrade_finish(struct touch *ts)
{
    u16 cmd = 0;
    u16 wdata = 0;

    /* MCU Reset Release */
    cmd = REG_ISP_MODE; 
    wdata = MCU_RESET_RELEASE;
    touch_upgrade_getnset16(ts, cmd, wdata, MCU_RESET_BITMASK);

    return true;
}

static bool touch_upgrade_check(struct touch *ts, const u8 *fwData, u32 fwSize, bool forcedFlag)
{
    u16 rdata = 0;
    u16 flashAddr = 0;
    u16 fileVer = 0;
    bool ret = false; /* don't upgrade */

    mutex_lock(&ts->mutex);

    /* Prepare to upgrade F/W */
    if (touch_upgrade_preparation(ts) == false) {
        goto FW_VER_FAIL; 
    }

    /* Set EEPROM to Read */
    if (touch_upgrade_start_sequence(ts, EMEM_MODE_READ) == false) {
        goto FW_VER_FAIL; 
    }

    /* if forced flag is ture, then do f/w upgrade without regard to f/w version */
    if (forcedFlag == false) {
        /* Read F/W Versions from both file and TSC IC */
        if (TSC_FILE_FW_VER_POS >= fwSize) {
            DBG_PRINT("F/W size(0x%x) is invalid.\n", fwSize);
            goto FW_VER_FAIL;
        }

        memcpy(&fileVer, &fwData[TSC_FILE_FW_VER_POS], sizeof(fileVer)); 
        flashAddr = TSC_FLASH_FW_VER_POS;
        if (ts->pdata->i2c_read(ts->client, (u8 *)&flashAddr, sizeof(flashAddr), (u8 *)&rdata, sizeof(rdata)) < 0) {
            DBG_PRINT("FW Ver Check I2C Failed at addr(0x%x)\n", flashAddr);
            goto FW_VER_FAIL; 
        } 
        DBG_PRINT("= TSC FW Upgrade Check: Chip Version[0x%08x] VS. File Version[0x%08x] =\n\n", rdata, fileVer);

        /* check if file version is higher or no f/w on flash */
        if ((fileVer > rdata) || (rdata == 0xFFFF) || (rdata == 0x0)) {
            ret = true;
        } else {
            goto FW_VER_FAIL; 
        }
    }
    else {
        ret = true;
    }

    mutex_unlock(&ts->mutex);
    return ret;

FW_VER_FAIL:
    mutex_unlock(&ts->mutex);
    touch_hw_reset(ts, E_BOOTUP_DELAY_FAST);

    return false;
}

static bool touch_upgrade_start_sequence(struct touch *ts, EMEM_MODE eMode)
{
    u16 cmd = 0;
    u16 rdata = 0;
    u16 wdata = 0;
    u32 retry = 0;

    /* Wait until EEPROM state is standby */
    cmd = REG_EEPROM_MSTATE; 
    rdata = 0x0;
    retry = 0;
    do {
        mdelay(1);
        if (ts->pdata->i2c_read(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&rdata, sizeof(rdata)) < 0) {
            DBG_PRINT("I2C read failed cmd(0x%04X)\n", cmd);
        }
        if (retry > 3) {
            DBG_PRINT("[%d] EEPROM Standby flag (0x%04X) at (0x%04X)\n", retry, rdata, cmd);
        }
        retry++;
    } while (((rdata & 0x4) == 0) && (retry < BUSY_CHECK_RETRY_COUNT)); 
    mdelay(1);

    if (eMode != EMEM_MODE_READ) {
        /* Set EEPROM to Unprotect */
        cmd = REG_EEPROM_CTRL;
		wdata = EMEM_CTRL_UNPROTECT;
        touch_upgrade_getnset16(ts, cmd, wdata, EMEM_CTRL_XPROT_BITMASK);
    }

    /* Set EEPROM mode */
    cmd = REG_EEPROM_MODE;
    wdata = (u16)eMode;
    if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&wdata, sizeof(wdata)) < 0) {
        DBG_PRINT("I2C fail with cmd(0x%x):data(0x%x)\n", cmd, wdata);
        return false;
    }

    return true;
}

static bool touch_upgrade_end_sequence(struct touch *ts)
{
    u16 cmd = 0;
    u16 wdata = 0;

    /* Set EEPROM mode to Read */
    cmd = REG_EEPROM_MODE;
    wdata = EMEM_MODE_READ;
    if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&wdata, sizeof(wdata)) < 0) {
        DBG_PRINT("I2C fail with cmd(0x%x):data(0x%x)\n", cmd, wdata);
        return false;
    }

    /* Set EEPROM to Protect */
    cmd = REG_EEPROM_CTRL; 
    wdata = EMEM_CTRL_PROTECT;
    touch_upgrade_getnset16(ts, cmd, wdata, EMEM_CTRL_XPROT_BITMASK);

    return true;
}

static bool touch_upgrade_erase(struct touch *ts, u32 fwSize)
{
    u16 cmd = 0;
    u16 rdata = 0;
    u16 wdata = 0;
    u32 retry = 0;
    u32 i = 0;
    u32 numOfPage = (fwSize + EEPROM_PAGE_SIZE_BYTE - 1) / EEPROM_PAGE_SIZE_BYTE;

    /* Start of Erase Operation */
    DBG_PRINT(">>>> Start\n");
    if (touch_upgrade_start_sequence(ts, EMEM_MODE_ERASE) == false) {
        DBG_PRINT("touch_upgrade_start_sequence failed!\n");
        return false;
    }

    for (i = 0; i < (numOfPage * EEPROM_PAGE_SIZE_BYTE); i += EEPROM_PAGE_SIZE_BYTE) {
        u16 currentPageStartAddr = i;
        DBG_PRINT("EEPROM Page(%d) is being erased...\n", (i / EEPROM_PAGE_SIZE_BYTE));

        /* Load page */ 
        cmd = SWAP_16BITS(currentPageStartAddr);
        wdata = 0;
        if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&wdata, sizeof(wdata)) < 0) {
            return false;
        }
        cmd = SWAP_16BITS(currentPageStartAddr + 2);
        wdata = 0;
        if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&wdata, sizeof(wdata)) < 0) {
            return false;
        }

        /* Enable XENEEPROM Execution */
        cmd = REG_EEPROM_CTRL;
        wdata = EMEM_CTRL_XEN_ENABLE;
        touch_upgrade_getnset16(ts, cmd, wdata, EMEM_CTRL_XEN_BITMASK);

        /* Write 0 to the start address of the page */
        cmd = SWAP_16BITS(currentPageStartAddr);
        wdata = 0;
        if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&wdata, sizeof(wdata)) < 0) {
            return false;
        }

        /* Wait until EEPROM state is standby */
        cmd = REG_EEPROM_MSTATE; 
        rdata = 0x0;
        retry = 0;
        do {
            mdelay(2);
            if (ts->pdata->i2c_read(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&rdata, sizeof(rdata)) < 0) {
                DBG_PRINT("I2C read failed cmd(0x%04X)\n", cmd);
            }
            if (retry > 3) {
                DBG_PRINT("[%d] EEPROM Standby flag (0x%04X) at (0x%04X).\n", retry, rdata, cmd);
            }
            retry++;
        } while (((rdata & 0x4) == 0) && (retry < BUSY_CHECK_RETRY_COUNT)); 

        /* Disable XENEEPROM Execution */
        cmd = REG_EEPROM_CTRL;
        wdata = EMEM_CTRL_XEN_DISABLE;
        touch_upgrade_getnset16(ts, cmd, wdata, EMEM_CTRL_XEN_BITMASK);
    }

    if (touch_upgrade_end_sequence(ts) == false) {
        DBG_PRINT("touch_upgrade_end_sequence failed!\n");
        return false;
    }

    DBG_PRINT("<<<< End\n");
    /* End of Erase Operation */

    return true;
}

static bool touch_upgrade_program(struct touch *ts, const u8 *fwData, u32 fwSize)
{
    u16 cmd = 0;
    u16 rdata = 0;
    u16 wdata = 0;
    u16 retry = 0;

    u32 numOfPage = (fwSize + EEPROM_PAGE_SIZE_BYTE - 1) / EEPROM_PAGE_SIZE_BYTE;
    u32 pageIndex = 0; 

    /* Start of Program Operation */
    DBG_PRINT(">>>> Start\n");
    if (touch_upgrade_start_sequence(ts, EMEM_MODE_PGM) == false) {
        DBG_PRINT("touch_upgrade_start_sequence failed!\n");
        return false;
    }

    for (pageIndex = 0; pageIndex < numOfPage; pageIndex++) {
        u16 currentPageStartAddr = pageIndex * EEPROM_PAGE_SIZE_BYTE;
        u32 pageOffset = 0;
        u32 pageWriteLen = (pageIndex == numOfPage - 1) ? (fwSize - ((numOfPage - 1) * EEPROM_PAGE_SIZE_BYTE)) : EEPROM_PAGE_SIZE_BYTE;

        DBG_PRINT("page(%d) addr(0x%x) len(%d)\n", pageIndex, currentPageStartAddr, pageWriteLen);

        /* Write page data to page buffer */
        for (pageOffset = 0; pageOffset < pageWriteLen; pageOffset += sizeof(wdata)) {
            u16 bufAddr = currentPageStartAddr + pageOffset;
            cmd = SWAP_16BITS(bufAddr);
            if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&fwData[bufAddr], sizeof(wdata)) < 0) {
                return false;
            }
        }

        /* Enable XENEEPROM Execution */
        cmd = REG_EEPROM_CTRL;
        wdata = EMEM_CTRL_XEN_ENABLE;
        touch_upgrade_getnset16(ts, cmd, wdata, EMEM_CTRL_XEN_BITMASK);

        /* Write 0 to the start address of the page */
        cmd = SWAP_16BITS(currentPageStartAddr);
        wdata = 0;
        if (ts->pdata->i2c_write(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&wdata, sizeof(wdata)) < 0) {
            return false;
        }

        /* Wait until EEPROM state is standby */
        cmd = REG_EEPROM_MSTATE; 
        rdata = 0x0;
        retry = 0;
        do {
            mdelay(5);
            if (ts->pdata->i2c_read(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&rdata, sizeof(rdata)) < 0) {
                DBG_PRINT("I2C read failed cmd(0x%04X)\n", cmd);
            }
            if (retry > 3) {
                DBG_PRINT("[%d] EEPROM Standby flag (0x%04X) at (0x%04X)\n", retry, rdata, cmd);
            }
            retry++;
        } while (((rdata & 0x4) == 0) && (retry < BUSY_CHECK_RETRY_COUNT)); 

        /* Disable XENEEPROM Execution */
        cmd = REG_EEPROM_CTRL;
        wdata = EMEM_CTRL_XEN_DISABLE;
        touch_upgrade_getnset16(ts, cmd, wdata, EMEM_CTRL_XEN_BITMASK);

        DBG_PRINT("FW Upgrade Write Page(%d) of Total(%d) OK!\n", pageIndex, numOfPage);
    }

    if (touch_upgrade_end_sequence(ts) == false) {
        DBG_PRINT("touch_upgrade_end_sequence failed!\n");
        return false;
    }

    DBG_PRINT("<<<< End\n");
    /* End of Program Operation */

    return true;
}

static bool touch_upgrade_fw(struct touch *ts, const u8 *fwData, u32 fwSize)
{
    u32 flashAddr = 0;
    u16 rdata = 0;

    mutex_lock(&ts->mutex);

    /* Prepare to upgrade F/W */
    if (touch_upgrade_preparation(ts) == false) {
        goto FW_UPGRADE_FAIL;
    }

    if (touch_upgrade_erase(ts, fwSize) == false) {
        DBG_PRINT("FW Upgrade Erase Failed!\n");
        goto FW_UPGRADE_FAIL;
    }

    if (touch_upgrade_program(ts, fwData, fwSize) == false) {
        DBG_PRINT("FW Upgrade Program Failed\n");
        goto FW_UPGRADE_FAIL;
    }

    /* Start of Verify Operation */
    DBG_PRINT("FW Upgrade Verification...\n");

    /* Set EEPROM to Read */
    if (touch_upgrade_start_sequence(ts, EMEM_MODE_READ) == false) {
        goto FW_UPGRADE_FAIL; 
    }

    for (flashAddr = 0; flashAddr < fwSize; flashAddr += sizeof(rdata)) {
        u16 rAddr = SWAP_16BITS(flashAddr);
        u16 *pSrcData = (u16*)&fwData[flashAddr];
        if (ts->pdata->i2c_read(ts->client, (u8 *)&rAddr, sizeof(rAddr), (u8 *)&rdata, sizeof(rdata)) < 0) {
            DBG_PRINT("I2C read failed cmd(0x%04X)\n", rAddr);
            goto FW_UPGRADE_FAIL;
        }

        if (*pSrcData != rdata) {
            DBG_PRINT(" *** FW Upgrade Verification Failed!!! sdata[0x%0x] != rdata[0x%0x] at Addr[%d] \n", *pSrcData, rdata, flashAddr);
            goto FW_UPGRADE_FAIL;
        }
    }

    /* finish upgrading F/W */
    if (touch_upgrade_finish(ts) == false) {
        goto FW_UPGRADE_FAIL;
    }

    mutex_unlock(&ts->mutex);
    return true;

FW_UPGRADE_FAIL:
    mutex_unlock(&ts->mutex);

    touch_hw_reset(ts, E_BOOTUP_DELAY_FAST);

    return false;
}

static bool touch_upgrade_fw_with_file(struct touch *ts, bool forcedFlag)
{
	int ret;
	const struct firmware *fw_entry;
    struct i2c_client *this_client = ts->client;
    const char *fwFileName = TSC_FW_FILE_NAME;
    char *fw_data = NULL;
    int fw_size = 0;

    bool isFwReady = gp_stFwData->ready;
    u8 loadingFlag = gp_stFwData->loading;

    /* 
     * check if loading file is ready and being used. 
     * /sys/firmware/cubermotive_touch/loading,data 
     *    echo 1 > /sys/firmware/cubermotive_touch/loading
     *    cat $YOUR_HOTPLUG_FW_DIR/$YOUR_FIRMWARE > /sys/firmware/cubermotive_touch/data
     *    echo 0 > /sys/firmware/cubermotive_touch/loading 
     */
    if (isFwReady && (loadingFlag == 0)) {
        fw_data = gp_stFwData->pSrcBuf;
        fw_size = gp_stFwData->srcPos; 
        DBG_PRINT("loaded firmware(%d) is ready and being used.", fw_size);
    } else {
	    DBG_PRINT("looking for requested fwFileName=(%s)\n", fwFileName);
        /* 
         * the location to look for firmware should be the one of the following path
         * 1. fw_path_para(defined in kernel command line with "firmware_class.path = xxx")
         * 2. "/lib/firmware/updates",
         * 3. "/lib/firmware",
         * - Search priority is from No.1 to No.3.
         */
        ret = request_firmware(&fw_entry, fwFileName, &(this_client->dev));
        if (ret) {
            DBG_PRINT("touch firmware file not found!\n");
            printk("1> fw_path_para(defined in kernel command line with 'firmware_class.path = xxx')\n");
            printk("2> '/lib/firmware/updates',\n");
            printk("3> '/lib/firmware'\n"); 

            return false;
        }

        fw_data = fw_entry->data;
        fw_size = fw_entry->size;
    }

    if (touch_upgrade_check(ts, fw_data, fw_size, forcedFlag) == true) {
        u8 retryNum = 0;
        u8 retryNumMax = FW_UPGRADE_RETRY_COUNT;
        for (retryNum = 0; retryNum < retryNumMax; retryNum++) {
            DBG_PRINT("=> (%d/%d) CMT024 Touch F/W is being updated...\n", retryNum, retryNumMax); 
            if (touch_upgrade_fw(ts, fw_data, fw_size) == true) {
                DBG_PRINT("=> Touch F/W updated.\n\n"); 
                break;
            }
        }
    }
	DBG_PRINT("FW Update Complete!\r\n");

    if (gp_stFwData->ready) {
        gp_stFwData->ready = false;
        if (gp_stFwData->pSrcBuf) {
            kfree(gp_stFwData->pSrcBuf); gp_stFwData->pSrcBuf = NULL;
        }
    } else {
	    release_firmware(fw_entry);
    }

	return true;
}

static ssize_t touch_upgrade_fw_mgr_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{	
    struct touch *ts = cubermotive_ts;
    if (ts == NULL) {
        printk("Cannot find ts object!\r\n");
        return 0;
    }

    disable_irq(ts->irq);
    DBG_PRINT("touch irq(%d) is disabled!\n", ts->irq);

    /* turn on the power and reset of Touch IC */ 
    touch_hw_reset(ts, E_BOOTUP_DELAY_FAST);

    /* read the version of firmware in touch chip */
    if (ts->pdata->probe) {
        ts->pdata->probe(ts);
    }

    enable_irq(ts->irq);
    DBG_PRINT("touch irq_gpio(irq[%d]:gpio[%d]) is enabled!\n", ts->irq, ts->pdata->irq_gpio);

    return sprintf(buf, "\r\n");
}

static ssize_t touch_upgrade_fw_mgr_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)
{
    bool upgradeFlag = false;
    bool forcedFlag = false;
    bool unknownParameters = true;
    bool resetFlag = false;

    int i;
    struct touch *ts = cubermotive_ts;
    if (ts == NULL) {
        printk("Cannot find ts object!\r\n");
        return count;
    }

    /* check the parameters */
    DBG_PRINT("parameter is %s\n", buf);
    if ((count >= 2) && (buf[0] == '-')) {
        for (i = 1; i < count; i++) {
            switch(buf[i]) {
                case 'u': /* u - upgrade */
                    upgradeFlag = true;
                    unknownParameters = false;
                    break;
                case 'f': /* f - forcedly upgrade regardless of the version */ 
                    forcedFlag = true;
                    unknownParameters = false;
                    break;
                case 'r': /* r - IC reset */
                    resetFlag = true;
                    unknownParameters = false;
                    break;
                default :
                    break;
            }
        }
    }

    /* 
     * with the file - touch_upgrade_fw_mgr, firmware upgrade can be performed 
     * Read the fw version: cat touch_upgrade_fw_mgr
     * Do the fw upgrade: echo -[options] > touch_upgrade_fw_mgr
     */
    if (unknownParameters) {
        DBG_PRINT("How to use: echo -[options] > touch_upgrade_fw_mgr\n");
        DBG_PRINT("-------[option]-------\n");
        DBG_PRINT("\tu - do firmware upgrade\n");
        DBG_PRINT("\tf - forcedly upgrade regardless of the version\n");
        DBG_PRINT("\tr - do IC reset\n");
        DBG_PRINT("e.g. echo -uf > touch_upgrade_fw_mgr\n");
        DBG_PRINT("e.g. echo -r > touch_upgrade_fw_mgr\n");

        return count;
    }

    if (upgradeFlag) {
        disable_irq(ts->irq);
        DBG_PRINT("touch irq(%d) is disabled!\n", ts->irq);

        /* turn on the power and reset of Touch IC */ 
        touch_hw_reset(ts, E_BOOTUP_DELAY_FAST);

        touch_upgrade_fw_with_file(ts, forcedFlag);

        enable_irq(ts->irq);
        DBG_PRINT("touch irq_gpio(irq[%d]:gpio[%d]) is enabled!\n", ts->irq, ts->pdata->irq_gpio);
    } else {
        if (forcedFlag) {
            DBG_PRINT("'f' option must be used with 'u' option!\n");
        }
    }

    if (resetFlag) {
        disable_irq(ts->irq);
        DBG_PRINT("touch irq(%d) is disabled!\n", ts->irq);

        /* turn on the power and reset of Touch IC */ 
        touch_hw_reset(ts, E_BOOTUP_DELAY_FAST);
         
        enable_irq(ts->irq);
        DBG_PRINT("touch irq_gpio(irq[%d]:gpio[%d]) is enabled!\n", ts->irq, ts->pdata->irq_gpio);
    }
    return count;
}

static int touch_upgrade_sysfs_init(void)
{
    int ret;

    /* create a dir in /sys/firmware/cubermotive_touch */
    fw_kobj = kobject_create_and_add("cubermotive_touch", firmware_kobj);
    if (!fw_kobj) {
        DBG_PRINT("failed to create and add sysfs dir");
        return -ENOMEM;	
    }

    if (!(gp_stFwData = kzalloc(sizeof(struct st_touch_fw_data), GFP_KERNEL))) {
        DBG_PRINT("fw struct malloc error!\n");
        ret = -ENOMEM;
        goto err_free_fwdata;
    }
    gp_stFwData->ready = false;
    gp_stFwData->loading = 0;
    gp_stFwData->pSrcBuf = NULL;
    gp_stFwData->srcPos = 0;

    /* create the file "data", which is used to load fw data */ 
    ret = sysfs_create_bin_file(fw_kobj, &touch_upgrade_fw_data_attr);
	if (ret < 0) {
        DBG_PRINT("failed to create sysfs bin file");
		goto err_create_sysfs_data;
	}

    /* with the file - "loading", data loading beginning/end */
    ret = sysfs_create_file(fw_kobj, &touch_upgrade_fw_loading_attrb.attr);
    if (ret) {
        DBG_PRINT("failed to create sysfs loading file");
        goto err_create_sysfs_loading;
    }

    /* with the file - "touch_upgrade_fw_mgr", firmware upgrade can be performed */
    ret = sysfs_create_file(fw_kobj, &touch_upgrade_fw_mgr_attrb.attr);
    if (ret) {
        DBG_PRINT("failed to create sysfs mgr file");
        goto err_create_sysfs_mgr;
    }

    return 0;

err_create_sysfs_mgr:
    sysfs_remove_file(fw_kobj, &touch_upgrade_fw_mgr_attrb.attr);
err_create_sysfs_loading:
    sysfs_remove_file(fw_kobj, &touch_upgrade_fw_loading_attrb.attr);
err_create_sysfs_data:
    sysfs_remove_bin_file(fw_kobj, &touch_upgrade_fw_data_attr);
err_free_fwdata:
    kfree(gp_stFwData); gp_stFwData = NULL;

    kobject_put(fw_kobj);
    return ret;
}

static void touch_upgrade_sysfs_exit(void)
{
    sysfs_remove_file(fw_kobj, &touch_upgrade_fw_mgr_attrb.attr);
    sysfs_remove_file(fw_kobj, &touch_upgrade_fw_loading_attrb.attr);
    sysfs_remove_bin_file(fw_kobj, &touch_upgrade_fw_data_attr);
    kfree(gp_stFwData); gp_stFwData = NULL;

    kobject_put(fw_kobj);
}
#endif /* #if UPGRADE_FW_ENABLE */

//----------------------------------------------
// Touch i2c control function
//----------------------------------------------
s32 cubermotive_ts_i2c_read(struct i2c_client *client, u8 *cmd, u32 cmd_len, u8 *data, u32 len)
{
    struct i2c_msg msg[2];
    s32 ret = 0;
    u8 i = 0;
    u8 cmd_tmp[10] = {0, };
    u8 retryCount = 0;

    if ((len == 0) || (data == NULL)) {
        dev_err(&client->dev, "I2C read error: Null pointer or length == 0\n");	
        return 	-1;
    }

    memset(cmd_tmp, 0x00, sizeof(cmd_tmp));

    if (cmd_len)	{
        for (i = 0; i < cmd_len; i++) {
            cmd_tmp[i] = cmd[cmd_len -1 -i];
        }
    }

    memset(msg, 0x00, sizeof(msg));
    msg[0].addr     = client->addr;
    msg[0].flags    = client->flags & I2C_M_TEN;
    msg[0].len      = cmd_len;
    msg[0].buf      = cmd_tmp;

    msg[1].addr     = client->addr;
    msg[1].flags    = client->flags & I2C_M_TEN;
    msg[1].flags    |= I2C_M_RD;
    msg[1].len      = len;
    msg[1].buf      = data;

#if I2C_RETRY_COUNT 
    do {
        if ((ret = i2c_transfer(client->adapter, msg, 2)) != 2) {
            dev_err(&client->dev, "Retry(%d) I2C read error: (%d) reg: 0x%02X%02X%02X%02X len: %d\n", 
                    retryCount, ret, cmd_tmp[0], cmd_tmp[1], cmd_tmp[2], cmd_tmp[3], len);
        } else {
            break;
        }
    } while (++retryCount <= I2C_RETRY_COUNT);
#else
    if ((ret = i2c_transfer(client->adapter, msg, 2)) != 2) {
		dev_err(&client->dev, "I2C read error: (%d) reg: 0x%02X%02X%02X%02X len: %d\n", 
				, ret, cmd_tmp[0], cmd_tmp[1], cmd_tmp[2], cmd_tmp[3], len);
        return -EIO;
    }
#endif

    return 	len;
}

s32 cubermotive_ts_i2c_write(struct i2c_client *client, u8 *cmd, u32 cmd_len, u8 *data, u32 len)
{
    s32 ret = 0;
    u8 block_data[10] = {0, };
    u8 i = 0;
    u8 cmd_tmp[10] = {0, };
    u8 retryCount = 0;

    if ((cmd_len + len) >= sizeof(block_data)) {
        dev_err(&client->dev, "I2C write error: wdata overflow reg: 0x%X len: %d\n", 
                cmd[0], cmd_len + len);
        return	-1;
    }

    memset(block_data, 0x00, sizeof(block_data));
    memset(cmd_tmp, 0x00, sizeof(cmd_tmp));

    if (cmd_len) {
        for (i = 0; i < cmd_len; i++) {
            cmd_tmp[i] = cmd[cmd_len -1 -i];
        }
    }

    if (cmd_len) {
        memcpy(&block_data[0], &cmd_tmp[0], cmd_len);
    }

    if (len) {
        memcpy(&block_data[cmd_len], &data[0], len);
    }

#if I2C_RETRY_COUNT 
    do {
        if ((ret = i2c_master_send(client, block_data, (cmd_len + len))) < 0) {
            dev_err(&client->dev, "Retry(%d) I2C write error: (%d) reg: 0x%02X%02X%02X%02X len: %d\n", 
                    retryCount, ret, cmd[0], cmd[1], cmd[2], cmd[3], len);
        } else { 
            break;
        }
    } while (++retryCount <= I2C_RETRY_COUNT);
#else
    if ((ret = i2c_master_send(client, block_data, (cmd_len + len))) < 0) {
        dev_err(&client->dev, "I2C write error: (%d) reg: 0x%02X%02X%02X%02X len: %d\n", 
                ret, cmd[0], cmd[1], cmd[2], cmd[3], len);
        return ret;
    }
#endif

    return len;
}

//----------------------------------------------
// Touch initialize & finalize function
//----------------------------------------------
void cubermotive_ts_enable(struct touch *ts)
{
    if (ts->enabled == false) {
        enable_irq(ts->irq);
        DBG_PRINT("touch irq(%d) is enabled!\n", ts->irq);

        ts->enabled = true;
    }
}

void cubermotive_ts_disable(struct touch *ts)
{
    if (ts->enabled == true) {
        disable_irq(ts->irq);
        DBG_PRINT("touch irq(%d) is disabled!\n", ts->irq);

        ts->enabled = false;

        if (ts->pdata->event_clear)
            ts->pdata->event_clear(ts);
    }
}

s32 cubermotive_ts_early_probe(struct touch *ts)
{
    // nothing to do...
    DBG_PRINT("called\n");
    return 0;
}

s32 cubermotive_ts_probe(struct touch *ts)
{
    u16 cmd = REG_FIRMWARE_VERSION;
    u16 rdata = 0;

    /* 
     * for some low-power models such as RCUs, smart watches, 
     * due to TSC's sleep mode, in order to read data via I2C bus, gpio control should be needed 
     */ 
#if PROBE_WAKEUP_ENABLE
    /* TSC wake-up to read data */
    gpio_direction_output(ts->pdata->irq_gpio, 0);
    gpio_set_value(ts->pdata->irq_gpio, 0);
    mdelay(1);
#endif

    /* Display Touch Screen Information */
    if (ts->pdata->i2c_read(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&rdata, sizeof(rdata)) < 0) {
        DBG_PRINT("fail to get touch ic firmware version.\n");
        return	-1;
    }

#if PROBE_WAKEUP_ENABLE
    /* restore gpio for irq */
    gpio_set_value(ts->pdata->irq_gpio, 1);
    gpio_direction_input(ts->pdata->irq_gpio);
#endif

    ts->fw_version = rdata;

    DBG_PRINT("touch ic firmware version : 0x%x \n", rdata);

    return 	0;
}



//----------------------------------------------
// Touch data processing function
//----------------------------------------------
void cubermotive_ts_work(struct touch *ts)
{
    u8 find_slot = 0;
    u16 cmd = 0;
    u32 ids = 0;
    s32 i = 0;
    touch_packet_t tTouchReadPkt;

    mutex_lock(&ts->mutex);

    cmd = REG_TOUCH_DATA_BASE;
    ts->pdata->i2c_read(ts->client, (u8 *)&cmd, sizeof(cmd), (u8 *)&tTouchReadPkt, sizeof(touch_packet_t));

    if (tTouchReadPkt.contactCount <= ts->pdata->max_fingers) {
        u8 cnt = 0;
        for (cnt = 0; cnt < tTouchReadPkt.contactCount; cnt++) {
            u32 id;
            u32 x;
            u32 y;

            id = tTouchReadPkt.fingers[cnt].x >> 12;
            x = (tTouchReadPkt.fingers[cnt].x & 0xfff);
            y = (tTouchReadPkt.fingers[cnt].y & 0xfff);

            DBG_TOUCH("cmd=0x%08x, id=%d, x=%d, y=%d\n", cmd, id, x, y);

            if ((x > ts->pdata->abs_max_x) || (y > ts->pdata->abs_max_y)) {
                if (ts->pdata->event_clear) {	
                    ts->pdata->event_clear(ts);
                }
                DBG_TOUCH("ERROR -> x(%d) or y(%d) value overflow!\n", x, y);
                continue;
            }

            if (ts->pdata->id_max) {
                if ((id > ts->pdata->id_max) || (id < ts->pdata->id_min)) {
                    if (ts->pdata->event_clear) {
                        ts->pdata->event_clear(ts);
                    }
                    DBG_TOUCH("ERROR -> id(%d) value overflow!\n", id);
                    continue;
                }

                if ((find_slot = cubermotive_ts_id_tracking(ts, id)) == 0xFF) {
                    DBG_TOUCH("ERROR -> empty slot not found!\n");
                    continue;
                }
            } else {
                if (id == 0) {	
                    continue;
                }

                find_slot = cnt;
            }

            if (ts->finger[find_slot].event == TS_EVENT_UNKNOWN) {
                ts->finger[find_slot].event	= TS_EVENT_PRESS;
            } else if ((ts->finger[find_slot].event == TS_EVENT_PRESS) || (ts->finger[find_slot].event == TS_EVENT_MOVE)) {
                ts->finger[find_slot].event = TS_EVENT_MOVE;
            }

            ts->finger[find_slot].status    = true;
            ts->finger[find_slot].id        = id;
            ts->finger[find_slot].x         = x;
            ts->finger[find_slot].y         = y;
            ts->finger[find_slot].area      = ts->pdata->area_max;
            ts->finger[find_slot].pressure  = ts->pdata->press_max;
            ids |= 1 << find_slot;
        }
    }

    for (i = 0; i < ts->pdata->max_fingers; i++) {
        if (!(ids & (1 << i))) {
            if (ts->finger[i].event != TS_EVENT_UNKNOWN) {
                ts->finger[i].status    = true;
                ts->finger[i].event     = TS_EVENT_RELEASE;
            }
        }
    }

    ts->pdata->report(ts);

    mutex_unlock(&ts->mutex);
}

u8 cubermotive_ts_id_tracking(struct touch *ts, u8 find_id)
{
    u8 find_slot = 0xFF;
    s32 i = 0;

    for (i = 0; i < ts->pdata->max_fingers; i++) {
        if (ts->finger[i].id == find_id) {
            find_slot = i;
        }

        if ((ts->finger[i].event == TS_EVENT_UNKNOWN) && (find_slot == 0xFF)) {
            find_slot = i;
        }
    }
    return find_slot;
}

static irqreturn_t touch_irq(s32 irq, void *handle)
{
    struct touch *ts = handle;

    DBG_TOUCH("called IRQ(%d)\n", irq);

    if (ts->pdata->irq_mode == IRQ_MODE_NORMAL) {
        queue_work(ts->work_queue, &ts->work);	
    } else if (ts->pdata->irq_mode == IRQ_MODE_THREAD) {
        disable_irq_nosync(ts->irq);
        queue_work(ts->work_queue, &ts->work);	
        enable_irq(ts->irq);
    }

    return IRQ_HANDLED;
}

static void touch_work_q(struct work_struct *work)
{
    struct touch *ts = container_of(work, struct touch, work);

    ts->pdata->touch_work(ts);
}

static void touch_key_report(struct touch *ts, u8 button_data)
{
    static button_u	button_old; 
    button_u button_new;

    button_new.ubyte = button_data;
    if (button_old.ubyte != button_new.ubyte) {
        if ((button_old.bits.bt0_press != button_new.bits.bt0_press) && (ts->pdata->keycnt > 0)) {
            if (button_new.bits.bt0_press)  input_report_key(ts->input, ts->pdata->keycode[0], true);
            else                            input_report_key(ts->input, ts->pdata->keycode[0], false);

            DBG_TOUCH_KEY("keycode[0](0x%04X) %s\n", 
                    ts->pdata->keycode[0], button_new.bits.bt0_press ? "press":"release");
        }

        if ((button_old.bits.bt1_press != button_new.bits.bt1_press) && (ts->pdata->keycnt > 1)) {
            if (button_new.bits.bt1_press)  input_report_key(ts->input, ts->pdata->keycode[1], true);
            else                            input_report_key(ts->input, ts->pdata->keycode[1], false);

            DBG_TOUCH_KEY("keycode[1](0x%04X) %s\n", 
                    ts->pdata->keycode[1], button_new.bits.bt1_press ? "press":"release");
        }

        if ((button_old.bits.bt2_press != button_new.bits.bt2_press) && (ts->pdata->keycnt > 2)) {
            if (button_new.bits.bt2_press)	input_report_key(ts->input, ts->pdata->keycode[2], true);
            else							input_report_key(ts->input, ts->pdata->keycode[2], false);

            DBG_TOUCH_KEY("keycode[2](0x%04X) %s\n", 
                    ts->pdata->keycode[2], button_new.bits.bt2_press ? "press":"release");
        }

        if ((button_old.bits.bt3_press != button_new.bits.bt3_press) && (ts->pdata->keycnt > 3)) {
            if (button_new.bits.bt3_press)	input_report_key(ts->input, ts->pdata->keycode[3], true);
            else							input_report_key(ts->input, ts->pdata->keycode[3], false);

            DBG_TOUCH_KEY("keycode[3](0x%04X) %s\n", 
                    ts->pdata->keycode[3], button_new.bits.bt3_press ? "press":"release");
        }

        if ((button_old.bits.bt4_press != button_new.bits.bt4_press) && (ts->pdata->keycnt > 4)) {
            if (button_new.bits.bt4_press)	input_report_key(ts->input, ts->pdata->keycode[4], true);
            else							input_report_key(ts->input, ts->pdata->keycode[4], false);

            DBG_TOUCH_KEY("keycode[4](0x%04X) %s\n", 
                    ts->pdata->keycode[4], button_new.bits.bt4_press ? "press":"release");
        }

        if ((button_old.bits.bt5_press != button_new.bits.bt5_press) && (ts->pdata->keycnt > 5)) {
            if (button_new.bits.bt5_press)	input_report_key(ts->input, ts->pdata->keycode[5], true);
            else							input_report_key(ts->input, ts->pdata->keycode[5], false);

            DBG_TOUCH_KEY("keycode[5](0x%04X) %s\n", 
                    ts->pdata->keycode[5], button_new.bits.bt5_press ? "press":"release");
        }

        if ((button_old.bits.bt6_press != button_new.bits.bt6_press) && (ts->pdata->keycnt > 6)) {
            if (button_new.bits.bt6_press)	input_report_key(ts->input, ts->pdata->keycode[6], true);
            else							input_report_key(ts->input, ts->pdata->keycode[6], false);

            DBG_TOUCH_KEY("keycode[6](0x%04X) %s\n", 
                    ts->pdata->keycode[6], button_new.bits.bt6_press ? "press":"release");
        }

        if ((button_old.bits.bt7_press != button_new.bits.bt7_press) && (ts->pdata->keycnt > 7)) {
            if (button_new.bits.bt7_press)	input_report_key(ts->input, ts->pdata->keycode[7], true);
            else							input_report_key(ts->input, ts->pdata->keycode[7], false);

            DBG_TOUCH_KEY("keycode[7](0x%04X) %s\n", 
                    ts->pdata->keycode[7], button_new.bits.bt7_press ? "press":"release");
        }

        button_old.ubyte = button_new.ubyte;
    }
}

//----------------------------------------------
static void touch_report_protocol_a(struct touch *ts)
{
    s32 id;

    for (id = 0; id < ts->pdata->max_fingers; id++) {
        if (ts->finger[id].event == TS_EVENT_UNKNOWN) {
            continue;
        }

        if (ts->finger[id].event != TS_EVENT_RELEASE) {
            if (ts->pdata->id_max)      input_report_abs(ts->input, ABS_MT_TRACKING_ID, ts->finger[id].id);
            if (ts->pdata->area_max)    input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, ts->finger[id].area ? ts->finger[id].area : 10);
            if (ts->pdata->press_max)   input_report_abs(ts->input, ABS_MT_PRESSURE, ts->finger[id].pressure);

            input_report_abs(ts->input, ABS_MT_POSITION_X, ts->finger[id].x);
            input_report_abs(ts->input, ABS_MT_POSITION_Y, ts->finger[id].y);

            DBG_TOUCH("id = %d, x = %d, y = %d\n", ts->finger[id].id, ts->finger[id].x, ts->finger[id].y);
        }
        else {
            ts->finger[id].event = TS_EVENT_UNKNOWN;
            DBG_TOUCH("release id = %d\n", ts->finger[id].id);
        }

        input_mt_sync(ts->input);
    }

    input_sync(ts->input);
}

//----------------------------------------------
static void touch_report_protocol_b(struct touch *ts)
{
    s32	id;
    char *event_str[] = {"unknown", "press", "move", "release"};

    for (id = 0; id < ts->pdata->max_fingers; id++) {
        if ((ts->finger[id].event == TS_EVENT_UNKNOWN) || (ts->finger[id].status == false))	continue;

        input_mt_slot(ts->input, id);	
        ts->finger[id].status = false;	

        if (ts->finger[id].event != TS_EVENT_RELEASE) {
            input_report_abs(ts->input, ABS_MT_TRACKING_ID, ts->finger[id].id);
            input_report_abs(ts->input, ABS_MT_POSITION_X,  ts->finger[id].x);
            input_report_abs(ts->input, ABS_MT_POSITION_Y,  ts->finger[id].y);
            input_report_key(ts->input, BTN_TOUCH, 1);

            if (ts->pdata->area_max)    input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, ts->finger[id].area ? ts->finger[id].area : 10);
            if (ts->pdata->press_max)   input_report_abs(ts->input, ABS_MT_PRESSURE, ts->finger[id].pressure);

            DBG_TOUCH("event = %s, slot = %d, id = %d, x = %d, y = %d\n", 
                    event_str[ts->finger[id].event],  id, ts->finger[id].id, ts->finger[id].x, ts->finger[id].y);
        } else {
            DBG_TOUCH("event = %s, slot = %d, id = %d\n", 
                    event_str[ts->finger[id].event], id, ts->finger[id].id);
            ts->finger[id].event = TS_EVENT_UNKNOWN;
            input_report_abs(ts->input, ABS_MT_TRACKING_ID, -1);
            input_report_key(ts->input, BTN_TOUCH, 0);
        }
    }
    input_sync(ts->input);
}

static void touch_event_clear(struct touch *ts)
{
    u8 id;

    for (id = 0; id < ts->pdata->max_fingers; id++) {
        if (ts->finger[id].event == TS_EVENT_MOVE) {
            ts->finger[id].status	= true;
            ts->finger[id].event 	= TS_EVENT_RELEASE;
        }
    }
    ts->pdata->report(ts);
    if (ts->pdata->keycode)
        ts->pdata->key_report(ts, 0x00);
}

static s32 touch_input_open(struct input_dev *input)
{
    struct touch *ts;

    DBG_PRINT("called");
    ts = input_get_drvdata(input);

    if (ts->enabled == true) {
        DBG_PRINT("already enabled\n");
        return 0;
    }

#if INPUT_PM_ENABLE
    touch_resume_pm(&ts->client->dev);
#else
    ts->pdata->enable(ts);
#endif /* End of #if INPUT_PM_ENABLE */

    return 0;
}

static void touch_input_close(struct input_dev *input)
{
    struct touch *ts;

    DBG_PRINT("called");
    ts = input_get_drvdata(input);

    if (ts->enabled == false) {
        DBG_PRINT("already disbled\n");
        return;
    }

#if INPUT_PM_ENABLE
    touch_suspend_pm(&ts->client->dev);
#else
    ts->pdata->disable(ts);
#endif /* End of #if INPUT_PM_ENABLE */
}

static s32 touch_check_functionality(struct touch_pdata *pdata)
{
    if (!pdata) {
        DBG_PRINT("Error : Platform data is NULL pointer!\n");	
        return	-1;
    }

    pdata->name = TS_INPUT_NAME;
    pdata->irq_mode = IRQ_MODE_THREAD;	// IRQ_MODE_THREAD, IRQ_MODE_NORMAL

    if (pdata->irq_mode == IRQ_MODE_THREAD)
        pdata->irq_flags = IRQF_TRIGGER_FALLING | IRQF_ONESHOT;
    else
        pdata->irq_flags = IRQF_TRIGGER_FALLING;

    pdata->max_fingers	= CUBERMOTIVE_TOUCH_FINGER_MAX;

    pdata->area_max		= 10; 
    pdata->press_max	= 255;
    pdata->id_max		= CUBERMOTIVE_TOUCH_FINGER_MAX - 1;
    pdata->id_min		= 0;
    pdata->keycnt		= CUBERMOTIVE_TOUCH_KEY_MAX;

#if XY_CHANGE_ENABLE
    if (XY_CHANGE_ENABLE) {
        /* SWAP x/y */
        u32 temp = pdata->abs_max_x;
        pdata->abs_max_x = pdata->abs_max_y;
        pdata->abs_max_y = temp;
    }
#endif

    pdata->wakeup = false;

    if (!pdata->power)          pdata->power = touch_power_ctrl;

    if (!pdata->i2c_read)       pdata->i2c_read	= cubermotive_ts_i2c_read;
    if (!pdata->i2c_write)      pdata->i2c_write = cubermotive_ts_i2c_write;

    if (!pdata->enable)         pdata->enable = cubermotive_ts_enable;
    if (!pdata->disable)        pdata->disable = cubermotive_ts_disable;

    if (!pdata->probe)          pdata->probe = cubermotive_ts_probe;

    if (!pdata->report) {
        if (pdata->id_max)      pdata->report = touch_report_protocol_b;
        else                    pdata->report = touch_report_protocol_a;
    }

    if (!pdata->keycode)        pdata->keycode = g_touchKeycodeBuf;

    if (!pdata->key_report)     pdata->key_report = touch_key_report;

    if (!pdata->touch_work)     pdata->touch_work = cubermotive_ts_work;

    if (!pdata->irq_func)       pdata->irq_func = touch_irq;

    if (!pdata->event_clear)    pdata->event_clear = touch_event_clear;

#if defined(CONFIG_HAS_EARLYSUSPEND)
    if (!pdata->resume)         pdata->resume   = touch_resume;
    if (!pdata->suspend)        pdata->suspend  = touch_suspend;
#endif

#if CHARGER_INFO_ENABLE
    if (!pdata->register_cb)    pdata->register_cb = touch_charger_register_callback;
#endif
    return	0;
}

//----------------------------------------------
static void touch_hw_reset(struct touch *ts, u8 delayMode)
{
    if (gpio_is_valid(ts->pdata->reset_gpio)) {
        if (ts->pdata->power) {
            /* power sequence with resetb & power(PVDD): reset low -> power on -> reset high -> 2ms active -> 1ms reset -> active */
            DBG_PRINT("power sequence with resetb & power(PVDD): reset low -> power on -> reset high\n");
            gpio_direction_output(ts->pdata->reset_gpio, 0);
            gpio_set_value(ts->pdata->reset_gpio, 0); 
            mdelay(1);

            ts->pdata->power(ts, 1, true);
            mdelay(5);

            gpio_set_value(ts->pdata->reset_gpio, 1); 
            mdelay(2);

            gpio_set_value(ts->pdata->reset_gpio, 0); 
            mdelay(1);

            gpio_set_value(ts->pdata->reset_gpio, 1); 
        } else {
            /* if there is no power control for touch, then just do reset (low -> high (2ms active) -> low (1ms reset) -> high) */
            DBG_PRINT("no power control for touch, then just do reset (high -> low -> high)\n");
            gpio_direction_output(ts->pdata->reset_gpio, 0);
            gpio_set_value(ts->pdata->reset_gpio, 0); 
            mdelay(1);

            gpio_set_value(ts->pdata->reset_gpio, 1); 
            mdelay(2);

            gpio_set_value(ts->pdata->reset_gpio, 0); 
            mdelay(1);

            gpio_set_value(ts->pdata->reset_gpio, 1); 
        }
    } else {
        if (ts->pdata->power) {
            /* power sequence without resetb: power on -> power off -> power on */
            DBG_PRINT("power sequence without resetb: power on -> power off -> power on\n");
            ts->pdata->power(ts, 1, true);
            mdelay(1);

            ts->pdata->power(ts, 0, true);
            mdelay(5);

            ts->pdata->power(ts, 1, true);
        } else {
            /* there is no way to control touch h/w power */
            DBG_PRINT("touch h/w reset error!\n");
        }
    }

    /* TSC boot-up delay */ 
    if (delayMode == E_BOOTUP_DELAY_NORMAL) {
        mdelay(5); 
    } else {
        udelay(500);
    }
}

//----------------------------------------------
static s32 touch_info_display(struct touch *ts)
{
    printk("--------------------------------------------------------\n");
    printk("           TOUCH SCREEN INFORMATION\n");
    printk("--------------------------------------------------------\n");
    if (gpio_is_valid(ts->pdata->irq_gpio))	{
        printk("TOUCH INPUT Name = %s\n", ts->pdata->name);

        switch (ts->pdata->irq_mode) {
            default	:
            case IRQ_MODE_THREAD:   printk("TOUCH IRQ Mode   = %s\n", "IRQ_MODE_THREAD");   break;
            case IRQ_MODE_NORMAL:   printk("TOUCH IRQ Mode   = %s\n", "IRQ_MODE_NORMAL");   break;
            case IRQ_MODE_POLLING:  printk("TOUCH IRQ Mode   = %s\n", "IRQ_MODE_POLLING");  break;
        }
        printk("TOUCH F/W Version = %d.%02d\n", ts->fw_version / 100, ts->fw_version % 100);

        printk("TOUCH FINGRES MAX = %d\n", ts->pdata->max_fingers);
        printk("TOUCH ABS X MAX = %d, TOUCH ABS X MIN = %d\n", ts->pdata->abs_max_x, ts->pdata->abs_min_x);
        printk("TOUCH ABS Y MAX = %d, TOUCH ABS Y MIN = %d\n", ts->pdata->abs_max_y, ts->pdata->abs_min_y);

        if (ts->pdata->area_max) {
            printk("TOUCH MAJOR MAX = %d, TOUCH MAJOR MIN = %d\n", ts->pdata->area_max, ts->pdata->area_min);
        }

        if (ts->pdata->press_max) {
            printk("TOUCH PRESS MAX = %d, TOUCH PRESS MIN = %d\n", ts->pdata->press_max, ts->pdata->press_min);
        }

        if (ts->pdata->id_max) {
            printk("TOUCH ID MAX = %d, TOUCH ID MIN = %d\n", ts->pdata->id_max, ts->pdata->id_min);
            printk("Mulit-Touch Protocol-B Used.\n");
        } else {
            printk("Mulit-Touch Protocol-A Used.\n");
        }

        if (gpio_is_valid(ts->pdata->reset_gpio)) {
            printk("H/W Reset function implemented\n");
        }
    } else {
        printk("TOUCH INPUT Name = %s\n", ts->pdata->name);
        printk("Dummy Touchscreen driver!\n");
    }
    printk("--------------------------------------------------------\n");

    return	0;
}

//----------------------------------------------
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 0, 0)
static s32 touch_probe(struct i2c_client *client)
#elif LINUX_VERSION_CODE >= KERNEL_VERSION(3, 0, 0) 
static s32 touch_probe(struct i2c_client *client, const struct i2c_device_id *client_id)
#else
static s32 touch_probe(struct i2c_client *client)
#endif
{
    s32 rc = -1;
    struct device *dev = &client->dev;
    struct touch *ts;
    struct touch_pdata *pdata;

    DBG_PRINT(">>>> Start");

    if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
        dev_err(&client->dev, "Not compatible i2c function\n");
        return -EIO;
    }

#ifdef CONFIG_OF 
    if (client->dev.of_node) {
        DBG_PRINT("Device Tree Based Touch Device Driver.\n");
        pdata = devm_kzalloc(&client->dev, sizeof(struct touch_pdata), GFP_KERNEL);
        if (!pdata) {
            dev_err(&client->dev, "Failed to allocate memory!\n");
            return -ENOMEM;
        }

        rc = touch_parse_dt(&client->dev, pdata);
        if (rc) {
            dev_err(&client->dev, "Failed to parse DT!\n");
            return rc;
        }

    }
    else 
#endif /* End of #ifdef CONFIG_OF */
    {
        DBG_PRINT("Platform Data Based Touch Device Driver.\n");
        pdata = client->dev.platform_data;
    }

    if (touch_check_functionality(pdata) < 0) {
        dev_err(&client->dev, "Platform data is not available!\n");
        return -EINVAL;
    }

    if (!(ts = kzalloc(sizeof(struct touch), GFP_KERNEL))) {
        dev_err(&client->dev, "touch struct malloc error!\n");			
        return	-ENOMEM;
    }
    ts->client	= client;
    ts->pdata 	= pdata;

#if CHARGER_INFO_ENABLE 
    ts->register_cb = pdata->register_cb;
    ts->callbacks.inform_charger = touch_charger_info_cb;
    if (ts->register_cb)
        ts->register_cb(&ts->callbacks);
#endif

    i2c_set_clientdata(client, ts);

    touch_init_gpio(ts->pdata);

#if PINCTRL_ENABLE
    /* Get pinctrl if target uses pinctrl */
    ts->pinctrl = devm_pinctrl_get(&client->dev);
    if (IS_ERR(ts->pinctrl)) {
        if (PTR_ERR(ts->pinctrl) == -EPROBE_DEFER)
            return	-EPROBE_DEFER;

        DBG_PRINT("Target does not use pinctrl ERR=%ld\n", PTR_ERR(ts->pinctrl));
        ts->pinctrl = NULL;
    }

    if (ts->pinctrl) {
        rc = pinctrl_configure(ts, true);
        if (rc) {
            DBG_PRINT("cannot set pinctrl state\n");
        }
    }
#endif /* End of #if PINCTRL_ENABLE */

    /* if you haven't known IRQ number of GPIO for TS interrupt pin, then find here and set it */
    if (client->irq) {
        ts->irq = client->irq;
        DBG_PRINT("client->irq assined to ts->irq = %d\n", ts->irq);
    } else {
        ts->irq = gpio_to_irq(ts->pdata->irq_gpio);
        DBG_PRINT("gpio_to_irq assined to ts->irq = %d\n", ts->irq);
    }

    if (ts->pdata->max_fingers) {
        if (!(ts->finger = kzalloc(sizeof(finger_t) * ts->pdata->max_fingers, GFP_KERNEL))) {
            kfree(ts);
            DBG_PRINT("touch data struct malloc error!\n");	
            return	-ENOMEM;
        }
    }

    if (ts->pdata->early_probe) {
        if ((rc = ts->pdata->early_probe(ts)) < 0) {	
            goto err_free_mem;
        }
    }

    dev_set_drvdata(dev, ts);

    if (touch_init_power(ts)) {
        DBG_PRINT("touch power init failed!\n");
        goto err_free_mem;
    }

    if (!(ts->input = input_allocate_device())) { 
        goto err_free_mem;
    }

    snprintf(ts->phys, sizeof(ts->phys), "%s/input0", dev_name(&client->dev));

    ts->input->open			= touch_input_open;
    ts->input->close		= touch_input_close;

    ts->input->name			= ts->pdata->name;
    ts->input->phys			= ts->phys;
    ts->input->dev.parent	= dev;
    ts->input->id.bustype	= BUS_I2C;

    set_bit(EV_SYN, ts->input->evbit);		
    set_bit(EV_ABS, ts->input->evbit);
    set_bit(BTN_TOUCH, ts->input->keybit); /* for multi-touch, indicates whether the tool is touching the device */

#if defined(CONFIG_MACH_FORTUNA_CMCC)
    set_bit(MT_TOOL_FINGER, ts->input->keybit);
    set_bit(EV_LED, ts->input->evbit);
    set_bit(LED_MISC, ts->input->ledbit);
#endif

#if TOUCH_DEVICE_TYPE_POINTER
    /* device type will be set to pointer */
    set_bit(INPUT_PROP_POINTER, ts->input->propbit);
    set_bit(INPUT_PROP_SEMI_MT, ts->input->propbit);
#else
    /* device type will be set to touch screen */
    set_bit(INPUT_PROP_DIRECT, ts->input->propbit);
#endif

    /* Register Touch Key Event */
    if (ts->pdata->keycode) {
        s32	key;

        set_bit(EV_KEY,	ts->input->evbit);

        for (key = 0; key < ts->pdata->keycnt; key++) {
            if (ts->pdata->keycode[key] <= 0) continue;
            set_bit(ts->pdata->keycode[key] & KEY_MAX, ts->input->keybit);
        }
    }

    input_set_abs_params(ts->input, ABS_MT_POSITION_X, ts->pdata->abs_min_x, ts->pdata->abs_max_x, 0, 0);
    input_set_abs_params(ts->input, ABS_MT_POSITION_Y, ts->pdata->abs_min_y, ts->pdata->abs_max_y, 0, 0);

    if (ts->pdata->area_max) {
        input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, ts->pdata->area_min, ts->pdata->area_max, 0, 0);
    }

    if (ts->pdata->press_max) {
        input_set_abs_params(ts->input, ABS_MT_PRESSURE, ts->pdata->press_min, ts->pdata->press_max, 0, 0);
    }

    if (ts->pdata->id_max) {
        input_set_abs_params(ts->input, ABS_MT_TRACKING_ID, ts->pdata->id_min, ts->pdata->id_max, 0, 0);

        /* added flags to func input_mt_init_slots() from kernel 3.7 */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(3, 7, 0) 
#if TOUCH_DEVICE_TYPE_POINTER
        input_mt_init_slots(ts->input, ts->pdata->max_fingers, INPUT_MT_POINTER);
#else
        input_mt_init_slots(ts->input, ts->pdata->max_fingers, INPUT_MT_DIRECT);
#endif
#else
        input_mt_init_slots(ts->input, ts->pdata->max_fingers);
#endif /* End of #if LINUX_VERSION_CODE >= KERNEL_VERSION(3, 7, 0) */
    }

    /* it will do nothing even though input_open called while registering input dev. */
    ts->enabled = true; 

    DBG_PRINT("Registering input device (%s)...\n", ts->input->name);

    input_set_drvdata(ts->input, ts);
    if ((rc = input_register_device(ts->input))) {
        dev_err(dev, "input(%s) register fail!\n", ts->input->name);
        goto err_free_input_mem;
    }

    mutex_init(&ts->mutex);

    if (ts->irq) {
        /* don't enable irq(ts->irq) automatically when requesting irq */
        irq_set_status_flags(ts->irq, IRQ_NOAUTOEN);

        switch(ts->pdata->irq_mode)	{
            case IRQ_MODE_THREAD:
                INIT_WORK(&ts->work, touch_work_q);
                if ((ts->work_queue = create_singlethread_workqueue("ts_work_queue")) == NULL) {	
                    goto err_free_input_mem;
                }

                if ((rc = request_threaded_irq(ts->irq, NULL, ts->pdata->irq_func, ts->pdata->irq_flags, ts->pdata->name, ts))) {
                    dev_err(dev, "irq %d request fail!\n", ts->irq);
                    goto err_free_input_mem;
                }
                DBG_PRINT("IRQ_MODE_THREAD: irq %d request ok!\n", ts->irq);
                break;

            case IRQ_MODE_NORMAL:
                INIT_WORK(&ts->work, touch_work_q);
                if ((ts->work_queue = create_singlethread_workqueue("ts_work_queue")) == NULL) {	
                    goto err_free_input_mem;
                }

                if ((rc = request_irq(ts->irq, ts->pdata->irq_func, ts->pdata->irq_flags, ts->pdata->name, ts))) {
                    dev_err(dev, "irq %d request fail!\n", ts->irq);
                    goto err_free_input_mem;
                }
                DBG_PRINT("IRQ_MODE_NORMAL: irq %d request ok!\n", ts->irq);
                break;

            case IRQ_MODE_POLLING:
                /* fall-through */
            default	:
                DBG_PRINT("IRQ_MODE(%d) is not supported\n", ts->pdata->irq_mode);
                break;
        } /* End of switch(ts->pdata->irq_mode)	*/
    }

    /* turn on the power and reset of Touch IC */ 
    touch_hw_reset(ts, E_BOOTUP_DELAY_FAST);

#if (UPGRADE_FW_ENABLE && UPGRADE_FW_ON_BOOT)
    if (touch_upgrade_check(ts, TSC_FW_ARRAY_NAME, sizeof(TSC_FW_ARRAY_NAME), false) == true) {
        u8 retryNum = 0;
        u8 retryNumMax = FW_UPGRADE_RETRY_COUNT;
        for (retryNum = 0; retryNum < retryNumMax; retryNum++) {
            DBG_PRINT("=> (%d/%d) CMT024 Touch F/W is being updated...\n", retryNum, retryNumMax); 
            if (touch_upgrade_fw(ts, TSC_FW_ARRAY_NAME, sizeof(TSC_FW_ARRAY_NAME)) == true) {
                DBG_PRINT("=> Touch F/W updated.\n\n"); 
                break;
            }
        }
    }
#endif

#if defined(CONFIG_HAS_EARLYSUSPEND)
    if (ts->pdata->suspend) ts->power.suspend = ts->pdata->suspend;
    if (ts->pdata->resume)  ts->power.resume  = ts->pdata->resume;

    ts->power.level = EARLY_SUSPEND_LEVEL_DISABLE_FB - 1;

    register_early_suspend(&ts->power);
#endif

    if (ts->pdata->probe) {
#if PROBE_FAIL_CHECK
        if ((rc = ts->pdata->probe(ts)) < 0) {
            dev_err(dev, "(%s) TSC probe failed! Unload driver!\n", ts->input->name);
            goto err_free_irq;
        }
#else
        ts->pdata->probe(ts);
#endif /* End of #if PROBE_FAIL_CHECK */
    }

    touch_info_display(ts);
#if (UPGRADE_FW_ENABLE)
    cubermotive_ts = ts;
#endif

#if defined(CONFIG_MACH_FORTUNA_CMCC)
    if (1) {
        struct device *factory_ts_dev;

        factory_ts_dev = device_create(sec_class, NULL, 0, ts, "tsp");
        if (unlikely(!factory_ts_dev)) {
            dev_err(&ts->client->dev, "Failed to create factory dev\n");
            rc = -ENODEV;
            goto err_create_sysfs;
        }

        rc = sysfs_create_link(&factory_ts_dev->kobj, &ts->input->dev.kobj, "input");
        if (rc < 0) {
            dev_err(&ts->client->dev, "%s: Failed to create input symbolic link %d\n", __func__, rc);
        }
    }
#endif

    /* I2C Touch Probing is done, enable irq here */
    enable_irq(ts->irq);
    DBG_PRINT("touch irq(%d) is enabled!\n", ts->irq);

    DBG_PRINT("<<<< End");
    return 0;

#if defined(CONFIG_MACH_FORTUNA_CMCC)
err_create_sysfs:
#endif

#if PROBE_FAIL_CHECK
err_free_irq:
#endif
    free_irq(ts->irq, ts);
    input_unregister_device(ts->input);
err_free_input_mem:
    input_free_device(ts->input);
    ts->input = NULL;
err_free_mem:
    kfree(ts->finger); ts->finger = NULL;
    kfree(ts); ts = NULL;
    return rc;
}

//----------------------------------------------
//
// Power Management function
//
//----------------------------------------------
#if defined(CONFIG_PM)
static int touch_suspend_pm(struct device *dev)
{
    struct touch *ts = dev_get_drvdata(dev);

    /* TSC enters deep sleep mode */
    DBG_PRINT("touch resetb & power go down!\n\n");

    ts->pdata->disable(ts);

#if PINCTRL_ENABLE 
    if (ts->pinctrl) {
        pinctrl_configure(ts, false);
    }
#endif

    /* power off */
    if (gpio_is_valid(ts->pdata->reset_gpio)) {
        gpio_direction_output(ts->pdata->reset_gpio, 0);
        gpio_set_value(ts->pdata->reset_gpio, 0); 
    }

    ts->pdata->power(ts, 0, true);
    mdelay(5);

    return 0;
}

static int touch_resume_pm(struct device *dev)
{
    struct touch *ts = dev_get_drvdata(dev);

    /* TSC enters active mode */
    DBG_PRINT("touch resetb & power go up!\n\n");

    /* power on */
    if (gpio_is_valid(ts->pdata->reset_gpio)) {
        gpio_direction_output(ts->pdata->reset_gpio, 0);
        gpio_set_value(ts->pdata->reset_gpio, 0); 
    }
    mdelay(1);

    ts->pdata->power(ts, 1, true);
    mdelay(5);

    if (gpio_is_valid(ts->pdata->reset_gpio)) {
        gpio_set_value(ts->pdata->reset_gpio, 1); 
    }
    mdelay(15);

#if PINCTRL_ENABLE 
    if (ts->pinctrl) {
        pinctrl_configure(ts, true);
    }
#endif

    ts->pdata->enable(ts);

#if CHARGER_INFO_ENABLE
    touch_charger_info_notify(ts);
#endif

    return 0;
}
#endif /* End of #if defined(CONFIG_PM) */

#if defined(CONFIG_HAS_EARLYSUSPEND) 
static void touch_suspend(struct early_suspend *h)
{
    struct touch *ts = container_of(h, struct touch, power);

    touch_suspend_pm(&ts->client->dev);
}

static void touch_resume(struct early_suspend *h)
{
    struct touch *ts = container_of(h, struct touch, power);

    touch_resume_pm(&ts->client->dev);
}
#endif /* End of #if defined(CONFIG_HAS_EARLYSUSPEND) */

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 0, 0)
static void touch_remove(struct i2c_client *client)
#elif LINUX_VERSION_CODE >= KERNEL_VERSION(3, 0, 0) 
static void touch_remove(struct i2c_client *client)
#else
static s32 touch_remove(struct device *dev)
#endif
{
#if LINUX_VERSION_CODE >= KERNEL_VERSION(3, 0, 0) 
    struct device *dev = &client->dev;
#endif

    struct touch *ts = dev_get_drvdata(dev);

    if (ts->irq) {                               
        free_irq(ts->irq, ts);
    }

    if (gpio_is_valid(ts->pdata->reset_gpio)) {
        gpio_free(ts->pdata->reset_gpio);
    }

    if (gpio_is_valid(ts->pdata->irq_gpio)) {
        gpio_free(ts->pdata->irq_gpio);
    }

    if (gpio_is_valid(ts->pdata->ldo_en_gpio)) {
        gpio_free(ts->pdata->ldo_en_gpio);
    }

    input_unregister_device(ts->input);

    dev_set_drvdata(dev, NULL);

    kfree(ts->finger); ts->finger = NULL;
    kfree(ts); ts = NULL;
}

/* you MUST implement power functions for touch contoller */
static void touch_power_onoff(struct touch *ts, s32 onOff)
{
    s32 rc = 0;	

    /* regulator_enable() will return > zero when the regulator is enabled. */
    /* Power supplied by PMIC(power management integrated circuits) */ 
    if (ts->pdata->vdd) {
        if (onOff) {
            /* Power On */
            if (regulator_is_enabled(ts->pdata->vdd) == 0) {
                rc = regulator_enable(ts->pdata->vdd);
                if (rc) {	
                    DBG_PRINT("VDD enabled failed!\n");
                } else { 									
                    DBG_PRINT("VDD enabled!\n");
                }
            } else {
                DBG_PRINT("VDD already enabled!\n");
            }
        } else {
            /* Power Off */
            if (regulator_is_enabled(ts->pdata->vdd) > 0) {
                rc = regulator_disable(ts->pdata->vdd);
                if (rc) {
                    DBG_PRINT("VDD disabled failed!\n");
                } else {
                    DBG_PRINT("VDD disabled!\n");
                }
            }
        }
    } /* End of if (ts->pdata->vdd) */

    /* Power supplied by GPIO controlled LDO(low-dropout regulator) */
    if (gpio_is_valid(ts->pdata->ldo_en_gpio)) {
        gpio_direction_output(ts->pdata->ldo_en_gpio, onOff);
        gpio_set_value(ts->pdata->ldo_en_gpio, onOff); 
    }

    mdelay(5);
    return;
}

#if PINCTRL_ENABLE
static int pinctrl_configure(struct touch *ts, bool active)
{
    struct i2c_client *client = ts->client;
    struct pinctrl_state *set_state_tsp;

    int retval;

    dev_info(&client->dev,"%s: %s\n", __func__, active ? "ACTIVE" : "SUSPEND");

    if (active) {
        set_state_tsp = pinctrl_lookup_state(ts->pinctrl, "tsp_en_gpio_active");
        if (IS_ERR(set_state_tsp)) {
            dev_info(&client->dev,"%s: cannot get pinctrl(tsp_en_gpio) active state\n", __func__);
            return PTR_ERR(set_state_tsp);
        }

    } else {
        set_state_tsp = pinctrl_lookup_state(ts->pinctrl, "tsp_en_gpio_suspend");
        if (IS_ERR(set_state_tsp)) {
            dev_info(&client->dev,"%s: cannot get pinctrl(tsp_en_gpio) sleep state\n", __func__);
            return PTR_ERR(set_state_tsp);
        }
    }

    retval = pinctrl_select_state(ts->pinctrl, set_state_tsp);
    if (retval) {
        dev_info(&client->dev,"%s: cannot set pinctrl %s state\n",
                __func__, active ? "active" : "suspend");
        return retval;
    }

    return 0;
}
#endif /* End of #if PINCTRL_ENABLE */

static s32 touch_power_ctrl(struct touch *ts, s32 onOff, bool log_en)
{
    s32 rc = -EINVAL;

    if (log_en) {
        DBG_PRINT("[Touch Power]:[%s]\n", onOff ? "On" : "Off");
    }

    /* TODO: you must implement and add the power function for you system */
    touch_power_onoff(ts, onOff);

    mdelay(2); /* you should adjust delay for your system */
    return rc;
}

static s32 touch_init_power(struct touch *ts)
{
    s32 rc = 0;

    DBG_PRINT("[TOUCH POWER] getting regulator information\n");

#if defined(CONFIG_MACH_STAR_SU660)
    struct regulator *iovdd = NULL;

    ts->pdata->vdd = regulator_get(NULL, "vcc_touch_3v1");		/* touch pvdd */
    if (IS_ERR(ts->pdata->vdd)) {
        ts->pdata->vdd = NULL;
        rc = PTR_ERR(ts->pdata->vdd);
        DBG_PRINT("Regulator for pvdd get failed rc=%d\n", rc);
        return rc;
    }

    ts->pdata->vcc_i2c = regulator_get(NULL, "vdd_onetouch");	/* touch sda/scl */
    if (IS_ERR(ts->pdata->vcc_i2c)) {
        ts->pdata->vcc_i2c = NULL;
        rc = PTR_ERR(ts->pdata->vcc_i2c);
        DBG_PRINT("Regulator for i2c get failed rc=%d\n", rc);
        return rc;
    }

    iovdd = regulator_get(NULL, "vcc_touch_1v8");				/* touch iovdd */
    if (IS_ERR(iovdd)) {
        iovdd = NULL;
        rc = PTR_ERR(iovdd);
        DBG_PRINT("Regulator for iovdd get failed rc=%d\n", rc);
        return rc;
    }

    if (regulator_enable(iovdd)) {
        DBG_PRINT("Touch IOVDD failed to turn on!\n");
    } else {
        DBG_PRINT("Touch IOVDD turned on!\n");
    }

    regulator_set_voltage(ts->pdata->vcc_i2c, 1800000, 1800000);

    if (regulator_enable(ts->pdata->vcc_i2c)) {
        DBG_PRINT("Touch I2C Power failed to turn on!\n");
    } else {
        DBG_PRINT("Touch I2C Power turned on!\n");
    }

#elif defined(CONFIG_MACH_FORTUNA_CMCC)
#ifdef CONFIG_OF
    ts->pdata->vdd = regulator_get(&ts->client->dev, "vddo");
#else
    ts->pdata->vdd = regulator_get(NULL, "pm8916_l6");
#endif
    if (IS_ERR(ts->pdata->vdd)) {
        ts->pdata->vdd = NULL;
        rc = PTR_ERR(ts->pdata->vdd);
        DBG_PRINT("Regulator get failed vddo rc=%d\n", rc);
        return rc;
    }
    DBG_PRINT("Regulator get for VDDO success\n");

#endif 

    return rc;
}

#ifdef CONFIG_OF
static s32 touch_parse_dt(struct device *dev, struct touch_pdata *pdata)
{
    struct device_node *np = dev->of_node;
    u32 temp;

    /* 표준 GPIO 속성명 사용 */
    pdata->reset_gpio = of_get_named_gpio(np, "reset-gpios", 0); 
    if (pdata->reset_gpio <= 0) { /* assume that gpio for touch resetb is not assigned to 0 */
        pdata->reset_gpio = GPIO_FOR_TS_RESETB; 
    }

    pdata->irq_gpio = of_get_named_gpio(np, "irq-gpios", 0);
    if (pdata->irq_gpio <= 0) { 
        pdata->irq_gpio = GPIO_FOR_TS_IRQ; 
    } else {
        DBG_PRINT("DT parsed OK. irq_gpio=%d\n", pdata->irq_gpio);
    }

    pdata->ldo_en_gpio = of_get_named_gpio(np, "ldo-en-gpios", 0);
    if (pdata->ldo_en_gpio <= 0) { 
        pdata->ldo_en_gpio = GPIO_FOR_TOUCH_LDO; 
    }

    /* 표준 터치스크린 해상도 속성 사용 */
    if (of_property_read_u32(np, "touchscreen-size-x", &temp) == 0) {
        pdata->abs_max_x = (u16)temp - 1;
    } else {
        /* fallback to old property name for backward compatibility */
        of_property_read_u32(np, "x_resolution", &temp);
        pdata->abs_max_x = (u16)temp - 1;
    }

    if (of_property_read_u32(np, "touchscreen-size-y", &temp) == 0) {
        pdata->abs_max_y = (u16)temp - 1;
    } else {
        /* fallback to old property name for backward compatibility */
        of_property_read_u32(np, "y_resolution", &temp);
        pdata->abs_max_y = (u16)temp - 1;
    }

    return 0;
}
#endif /* End of #ifdef CONFIG_OF */

static s32 touch_init_gpio(struct touch_pdata *pdata)
{
    s32 rc = -EINVAL;

    /* 1. Configuration for Reset GPIO */
    if (gpio_is_valid(pdata->reset_gpio)) {
        rc = gpio_request(pdata->reset_gpio, "touch_reset");
        if (rc < 0) {
            pr_err("%s: touch_reset(%d) gpio request fail\n", __func__, pdata->reset_gpio);
            return rc;
        }
        gpio_direction_output(pdata->reset_gpio, 1);
    }

    /* 2. Configuration for Interrupt GPIO */
    if (gpio_is_valid(pdata->irq_gpio)) {
        rc = gpio_request(pdata->irq_gpio, "touch_irq");
        if (rc < 0) {
            pr_err("%s: touch_irq(%d) gpio request fail\n", __func__, pdata->irq_gpio);
            return rc;
        }
        gpio_direction_input(pdata->irq_gpio);
    }

    /* 3. Configuration for LDO GPIO */
    if (gpio_is_valid(pdata->ldo_en_gpio)) {
        rc = gpio_request(pdata->ldo_en_gpio, "touch_ldo");
        if (rc < 0) {
            pr_err("%s: touch_ldo(%d) gpio request fail\n", __func__, pdata->ldo_en_gpio);
            return rc;
        }
        gpio_direction_output(pdata->ldo_en_gpio, 1);
    }
#if defined(CONFIG_ARCH_MSM) && defined(CONFIG_MACH_Q7LTE_KOR)
    gpio_tlmm_config(GPIO_CFG(pdata->ldo_en_gpio, 0,
                GPIO_CFG_OUTPUT, GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), GPIO_CFG_ENABLE);
#endif

    /* 4. Configuration for Other GPIOs */

    return rc;
}

static const struct i2c_device_id cubermotive_device_id[] = {
    { CUBERMOTIVE_TOUCH_NAME, 0 },
    { }
};

#ifdef CONFIG_OF
static struct of_device_id cubermotive_match_table[] = {
    { .compatible = "cubermotive,cubermotive_touch",},
    { },
};
MODULE_DEVICE_TABLE(of, cubermotive_match_table);
#else
#define cubermotive_match_table NULL
#endif

#if (INPUT_PM_ENABLE == 0) && (defined(CONFIG_PM) && !defined(CONFIG_HAS_EARLYSUSPEND))
static const struct dev_pm_ops cubermotive_touch_pm_ops = {
#if defined(CONFIG_PM_RUNTIME)
    SET_RUNTIME_PM_OPS(touch_suspend_pm, touch_resume_pm, NULL)
#else
    SET_SYSTEM_SLEEP_PM_OPS(touch_suspend_pm, touch_resume_pm)
#endif
};
#endif

static struct i2c_driver cubermotive_touch_driver = {
    .driver = {
        .owner          = THIS_MODULE,
        .name           = CUBERMOTIVE_TOUCH_NAME,
        .of_match_table = cubermotive_match_table,
#if (INPUT_PM_ENABLE == 0) && (defined(CONFIG_PM) && !defined(CONFIG_HAS_EARLYSUSPEND))
        .pm             = &cubermotive_touch_pm_ops,
#endif
    },
    .probe      = touch_probe,
    .remove     = touch_remove,
    .id_table   = cubermotive_device_id,
};

static s32 __init cubermotive_touch_init(void)
{
    int ret;
    DBG_PRINT("called");

    ret = i2c_add_driver(&cubermotive_touch_driver);
#if UPGRADE_FW_ENABLE
    if (ret >= 0) {
        if (touch_upgrade_sysfs_init() < 0) DBG_PRINT("failure - create the sys attribute file\n");
        else                                DBG_PRINT("success - create the sys attribute file\n");
    }
#endif 
    return ret;
}

static void __exit cubermotive_touch_exit(void)
{
    DBG_PRINT("called");

#if UPGRADE_FW_ENABLE
    touch_upgrade_sysfs_exit();
#endif
    i2c_del_driver(&cubermotive_touch_driver);
}

module_init(cubermotive_touch_init);
module_exit(cubermotive_touch_exit);

MODULE_AUTHOR("steve@cubermotive.com");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Touchscreen Controller Driver");
