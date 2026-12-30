#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
typedef int CM_USART_TypeDef;
typedef struct { int u16PinDir,u16PullUp,u16PinAttr; } stc_gpio_init_t;
enum { PIN_DIR_IN, PIN_PU_ON, PIN_ATTR_DIGITAL, GPIO_PORT_B, GPIO_PIN_04, GPIO_PIN_12, GPIO_PIN_TRST };
enum { DISABLE=0, ENABLE=1, PIN_RESET=0, PIN_SET=1, LL_OK=0 };
#define GPIO_SetDebugPort(a,b) ((void)0)
#define GPIO_StructInit(a) (*(a) = (stc_gpio_init_t){0})
#define GPIO_Init(a,b,c) ((void)(c))
int pb4(void);
extern uint32_t ms;
static inline int GPIO_ReadInputPins(int a,int b){return b==GPIO_PIN_04?pb4():1;}
static inline uint32_t SysTick_GetTick(void){return ms;}
static inline void DDL_DelayMS(uint32_t n){ms+=n;}
static inline void DDL_DelayUS(uint32_t n){
    static uint32_t us;
    us += n;
    ms += us / 1000U;
    us %= 1000U;
}
#define __get_PRIMASK() 0
#define __set_PRIMASK(a) ((void)(a))
#define __disable_irq() ((void)0)
#define EFM_REG_Unlock() ((void)0)
#define EFM_REG_Lock() ((void)0)
#define EFM_FWMC_Cmd(a) ((void)0)
#define EFM_SectorErase(a) (memset((void*)(a),255,8192),0)
#define EFM_Program(a,b,n) (memcpy((void*)(a),(b),(n)),0)
