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
#ifndef _CUBERMOTIVE_TOUCH_H_
#define _CUBERMOTIVE_TOUCH_H_

#ifdef CONFIG_HAS_EARLYSUSPEND
#include <linux/earlysuspend.h>
#endif

#include <linux/interrupt.h>

#define TO_STR(X)           #X
#define SWAP_16BITS(p) \
    ((((p) & 0xFF00) >> 8) | (((p) & 0x00FF) << 8))
#define SWAP_32BITS(p) \
    ((((p) & 0xFF000000) >> 24) | (((p) & 0x00FF0000) >> 8) | \
     (((p) & 0x0000FF00) << 8)  | (((p) & 0x000000FF) << 24))

typedef unsigned char           u8;
typedef unsigned short          u16;
typedef unsigned int            u32;
typedef unsigned long long      u64;
typedef signed char             s8;
typedef short                   s16;
typedef int                     s32;
typedef long long               s64;

//----------------------------------------------
// board-dependent define 
//----------------------------------------------
#define CUBERMOTIVE_TOUCH_NAME           "input_touch"
#define CUBERMOTIVE_TOUCH_I2C_SLAVE_ADDR (0x3c)

#if defined(CONFIG_MACH_FORTUNA_CMCC)
#define TS_INPUT_NAME           "sec_touchscreen"
#else
#define TS_INPUT_NAME           CUBERMOTIVE_TOUCH_NAME
#endif

#define CUBERMOTIVE_TOUCH_FINGER_MAX     6
#define CUBERMOTIVE_TOUCH_KEY_MAX        0

#if !defined(CONFIG_OF)
#define CUBERMOTIVE_TOUCH_RESOLUTION_X  1920 
#define CUBERMOTIVE_TOUCH_RESOLUTION_Y  1080
#define I2C_BUS_ID_FOR_TS               (0) /* I2C channel(bus) connected to TSC */
#endif

/* NOTE: Unused or Unassigned GPIO pin should be set to -1 */
#define UNUSED_GPIO             (-1)
#define GPIO_FOR_TS_IRQ         UNUSED_GPIO /* the number of GPIO for TSC interrupt */
#define GPIO_FOR_TS_RESETB      UNUSED_GPIO
#define GPIO_FOR_TOUCH_LDO      UNUSED_GPIO /* vdd_en-gpio */

#if defined(CONFIG_ARCH_MSM) && defined(MSM_GPIO_TO_INT)
#define	IRQ_NUM_FOR_TS_INTERRUPT    MSM_GPIO_TO_INT(GPIO_FOR_TS_IRQ)
#elif defined(CONFIG_ARCH_TEGRA)
#define IRQ_NUM_FOR_TS_INTERRUPT    TEGRA_GPIO_TO_IRQ(GPIO_FOR_TS_IRQ)
#else
#define IRQ_NUM_FOR_TS_INTERRUPT    (0)
#endif

//----------------------------------------------
// Common register address for firmware update
//----------------------------------------------
#define REG_ISP_MODE            SWAP_16BITS(0xF104) // ISP mode control
#define MCU_RESET_HOLD          (1 << 1)
#define MCU_RESET_RELEASE       (0 << 1)
#define MCU_RESET_BITMASK       (u16)(~(1 << 1))

#define REG_WDT_UNLOCK          SWAP_16BITS(0xF70C)
#define REG_WDT_ENABLE          SWAP_16BITS(0xF708)

#define WDT_UNLOCK_KEY          (0xCAFE)
#define WDT_ENABLE              (0x1)
#define WDT_DISABLE             (0x0)

/* EEPROM Control Register */
#define REG_EEPROM_CTRL         SWAP_16BITS(0xF400) 
#define REG_EEPROM_MODE         SWAP_16BITS(0xF404) 
#define REG_EEPROM_DLYCTRL      SWAP_16BITS(0xF408) 
#define REG_EEPROM_MSTATE       SWAP_16BITS(0xF40C) 
#define REG_EEPROM_ASTATE       SWAP_16BITS(0xF410) 
#define REG_EEPROM_UBCON        SWAP_16BITS(0xF414) 
#define REG_EEPROM_UBSAD        SWAP_16BITS(0xF418) 
#define REG_EEPROM_UBCNT        SWAP_16BITS(0xF41C) 
#define REG_EEPROM_UBCDATA      SWAP_16BITS(0xF420) 
#define REG_EEPROM_UBSTA        SWAP_16BITS(0xF424) 

#define EMEM_CTRL_PROTECT       (1 << 0)
#define EMEM_CTRL_UNPROTECT     (0 << 0)
#define EMEM_CTRL_XPROT_BITMASK (u16)(~(1 << 0))

#define EMEM_CTRL_XEN_ENABLE    (1 << 7)
#define EMEM_CTRL_XEN_DISABLE    (0 << 7)
#define EMEM_CTRL_XEN_BITMASK   (u16)(~(1 << 7))

typedef enum {
    EMEM_MODE_READ      = 0x000,
    EMEM_MODE_ERASE     = 0x004,
    EMEM_MODE_PGM       = 0x008,
} EMEM_MODE;

//----------------------------------------------
// Touch status & data register address
//----------------------------------------------
#define REG_FIRMWARE_VERSION	SWAP_16BITS(0xE026)
#define	REG_TOUCH_DATA_BASE     SWAP_16BITS(0xE000) 

//--------------------------------------------
// Touch Event type define
//--------------------------------------------
#define	TS_EVENT_UNKNOWN		0x00
#define	TS_EVENT_PRESS			0x01
#define	TS_EVENT_MOVE			0x02
#define	TS_EVENT_RELEASE		0x03

//--------------------------------------------
// Touch Interrupt mode define
//--------------------------------------------
#define	IRQ_MODE_THREAD			0
#define	IRQ_MODE_NORMAL			1
#define	IRQ_MODE_POLLING		2

typedef struct _finger_info_t {
    u16 x;             /* 0 to MAX_X_POS */
    u16 y;             /* 0 to MAX_Y_POS */    
	u16 reserve;       /* Reserved */    
} __attribute__((packed)) finger_info_t;

typedef struct _touch_packet_t {
    uint8_t contactCount;	/* 0 to MAX_CONTACT_POINTS */
    uint8_t Reserved;
    finger_info_t fingers[CUBERMOTIVE_TOUCH_FINGER_MAX];
    uint16_t ReserveArray[3];      /* 0 to 65535 */    
} __attribute__((packed)) touch_packet_t;


//--------------------------------------------
// Button struct (1 = press, 0 = release)
//--------------------------------------------
typedef struct button__t {
    u8 bt0_press	:1; // lsb
    u8 bt1_press	:1;		
    u8 bt2_press	:1;
    u8 bt3_press	:1;
    u8 bt4_press	:1;
    u8 bt5_press	:1;
    u8 bt6_press	:1;
    u8 bt7_press	:1; // msb
} __attribute__ ((packed)) button_t;

typedef union button__u {
    u8			ubyte;
    button_t	bits;
} __attribute__ ((packed)) button_u;

typedef struct finger__t {
    u32 status;		// true : ts data updated, false : no update data
    u32 event;		// ts event type
    u32 id;			// ts received id
    u32 x;			// ts data x
    u32 y;			// ts data y
    u32 area;		// ts finger area
    u32 pressure;	// ts finger pressure
} __attribute__ ((packed)) finger_t;

struct tsp_callbacks {
    void (*inform_charger) (struct tsp_callbacks *cb, bool status);
};

struct touch {
    s32                     irq;
    struct i2c_client       *client;
    struct touch_pdata      *pdata;
    struct input_dev        *input;
    char                    phys[32];

    finger_t                *finger; // finger data
    struct mutex            mutex;

    u8                      enabled; // interrupt status
    u8                      fw_version;

    struct workqueue_struct *work_queue;
    struct work_struct      work;

#if	defined(CONFIG_HAS_EARLYSUSPEND)
    struct early_suspend    power;
#endif	

    void (*register_cb)	    (void *callback); //charger info
    struct tsp_callbacks    callbacks; //charger info

    struct pinctrl          *pinctrl; //Pin mux 
};

struct i2c_client;
struct input_dev;
struct device;

//--------------------------------------------
// IRQ type & trigger action
//--------------------------------------------
// IRQF_TRIGGER_RISING, IRQF_TRIGGER_FALLING, IRQF_TRIGGER_HIGH, IRQF_TRIGGER_LOW
// IRQF_DISABLED, IRQF_SHARED, IRQF_IRQPOLL, IRQF_ONESHOT, IRQF_NO_THREAD
//--------------------------------------------
struct touch_pdata {
    char *name;

    s32  irq_gpio;
    s32  reset_gpio;	
    s32	 ldo_en_gpio;

    s32	 irq_mode;
    s32  irq_flags;			

    s32	 abs_max_x, abs_max_y;
    s32  abs_min_x, abs_min_y;

    s32  area_max, area_min;
    s32	 press_max, press_min;
    s32	 id_max, id_min;

    s32	 vendor, product, version;

    s32	 max_fingers;

    s32	 *keycode, keycnt;

    //--------------------------------------------
    // Control function 
    //--------------------------------------------
    irqreturn_t (*irq_func)     (s32 irq, void *handle);
    void        (*touch_work)   (struct touch *ts);

    void        (*report)       (struct touch *ts);
    void        (*key_report)   (struct touch *ts, u8 button_data);

    s32	        (*early_probe)  (struct touch *ts);
    s32	        (*probe)        (struct touch *ts);
    void        (*enable)       (struct touch *ts);
    void        (*disable)      (struct touch *ts);

    void        (*event_clear)  (struct touch *ts);

#ifdef	CONFIG_HAS_EARLYSUSPEND
    void        (*resume)       (struct early_suspend *h);
    void        (*suspend)      (struct early_suspend *h);
#endif

    void        (*register_cb)  (void *callback); 

    s32         (*power)        (struct touch *ts, s32 on, bool log_en);
    bool        wakeup;

    //--------------------------------------------
    // I2C control function
    //--------------------------------------------
    s32         (*i2c_write)    (struct i2c_client *client, u8 *cmd, u32 cmd_len, u8 *data, u32 len);
    s32         (*i2c_read)	    (struct i2c_client *client, u8 *cmd, u32 cmd_len, u8 *data, u32 len);

    struct regulator            *vdd;
    struct regulator            *vcc_i2c;
};

#endif /* end of #ifndef _CUBERMOTIVE_TOUCH_H_ */
