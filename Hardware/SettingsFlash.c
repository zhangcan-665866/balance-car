// Flash存储驱动模块（参数保存/页读写）：提供记录读写和写入条件检查，供 Settings 使用。
#include "Board.h"
#include "Settings.h"
#include <string.h>

// STM32F103C8：末两页为 0x0800F800、0x0800FC00，起始地址由链接脚本提供。
extern const uint8_t _settings_start[];
#define PAGE_BYTES 1024u
enum { ERRORS=FLASH_SR_PGERR | FLASH_SR_WRPRTERR };
_Static_assert(RECORD_BYTES<=PAGE_BYTES && RECORD_BYTES%2==0,"Flash record size");

void SettingsFlash_Read(unsigned page, void *record)
{
    if(page>1) { memset(record,0,RECORD_BYTES); return; }
    memcpy(record,_settings_start+page*PAGE_BYTES,RECORD_BYTES);
}

static int Complete(void)
{
    // 同一 Flash 忙时取指可能暂停。若外设卡死，独立看门狗仍可复位。
    uint32_t timeout=1000000u;
    while(FLASH->SR & FLASH_SR_BSY) if(--timeout==0) return 0;
    uint32_t status=FLASH->SR;
    FLASH->SR=ERRORS | FLASH_SR_EOP; // 写 1 清除
    return (status & (ERRORS | FLASH_SR_EOP))==FLASH_SR_EOP;
}

int SettingsFlash_Write(unsigned page, const void *record)
{
    if(page>1 || (uintptr_t)_settings_start!=0x0800F800u) return 0;
    // 再检查真实按键和驱动端。写 Flash 期间不允许电机带输出。
    if((GPIOA->IDR & (KEY1_PIN|KEY2_PIN))!=(KEY1_PIN|KEY2_PIN) ||
       (GPIOB->IDR & (KEY3_PIN|KEY4_PIN))!=(KEY3_PIN|KEY4_PIN) ||
       (GPIOB->ODR & STBY) || TIM1->CCR1 || TIM1->CCR2) return 0;
    if(!(RCC->CR & RCC_CR_HSIRDY) || (FLASH->SR & FLASH_SR_BSY)) return 0;
    uint32_t addr=(uint32_t)_settings_start+page*PAGE_BYTES;
    const uint8_t *src=record;
    Motor_Stop();
    IWDG_ReloadCounter();
    if(FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR=0x45670123u;
        FLASH->KEYR=0xCDEF89ABu;
    }
    if(FLASH->CR & FLASH_CR_LOCK) return 0;
    FLASH->SR=ERRORS | FLASH_SR_EOP;
    FLASH->CR=FLASH_CR_PER;
    FLASH->AR=addr;
    FLASH->CR|=FLASH_CR_STRT;
    int ok=Complete();
    FLASH->CR=0;
    IWDG_ReloadCounter();
    // 按地址顺序逐个半字写入，最后两个半字才是完整提交标记。
    for(unsigned i=0;ok && i<RECORD_BYTES;i+=2) {
        uint16_t word;
        memcpy(&word,src+i,sizeof word);
        volatile uint16_t *dst=(volatile uint16_t *)(addr+i);
        if(*dst!=0xFFFFu) { ok=0; break; }
        if(word==0xFFFFu) continue;
        FLASH->CR=FLASH_CR_PG;
        *dst=word;
        ok=Complete() && *dst==word;
        FLASH->CR=0;
    }
    FLASH->CR=FLASH_CR_LOCK;
    return ok;
}
