#include "f446.h"
#include "stm32f446xx.h"
#include <string.h>

#ifndef DBW_ENABLE_MOTOR
#error "Build must explicitly select monitor or bench actuator"
#endif

enum {
    SYS_HZ = 64000000, APB1_HZ = 32000000, PWM_PERIOD = 64000,
    EN = 0, DIS = 1, SF = 2, RUN = 10, PERMIT = 12, BENCH = 13,
    BRAKE_RELEASED = 14, HEARTBEAT = 15, FRAM_CS = 3, ADC_COUNT = 7,
    UART_CAPACITY = 128, UART_MASK = UART_CAPACITY - 1,
};

static volatile uint32_t milliseconds;
static volatile uint16_t scan[ADC_COUNT];
static uint16_t last_scan[ADC_COUNT];
static volatile uint8_t rx_head, rx_tail, tx_head, tx_tail;
static uint8_t rx_data[UART_CAPACITY], tx_data[UART_CAPACITY];
static volatile bool uart_error;
static bool bridge_enabled, pwm_initialized, fram_present;
#if DBW_ENABLE_MOTOR
static uint32_t bridge_started;
static int8_t last_direction;
static bool bridge_trip;
#endif

uint32_t SystemCoreClock = 16000000;

void SystemInit(void)
{
    /* The reset clock runs startup. Clock changes follow safe GPIO setup. */
}

void _init(void) {}
void _fini(void) {}

static bool wait_until(volatile const uint32_t *reg, uint32_t mask, uint32_t value,
                       unsigned loops)
{
    while (loops-- != 0u) {
        if ((*reg & mask) == value) {
            return true;
        }
    }
    return false;
}

static void pin_mode(GPIO_TypeDef *port, unsigned pin, unsigned mode, unsigned pull)
{
    unsigned shift = pin * 2u;
    port->PUPDR = (port->PUPDR & ~(3u << shift)) | (pull << shift);
    port->MODER = (port->MODER & ~(3u << shift)) | (mode << shift);
}

static void pin_af(GPIO_TypeDef *port, unsigned pin, unsigned af, unsigned pull)
{
    unsigned shift = (pin % 8u) * 4u;
    unsigned bank = pin / 8u;
    port->AFR[bank] = (port->AFR[bank] & ~(15u << shift)) | (af << shift);
    pin_mode(port, pin, 2, pull);
}

#if DBW_ENABLE_MOTOR
static bool pb_high(unsigned pin)
{
    return (GPIOB->IDR & (1u << pin)) != 0u;
}
#endif

void board_motor_stop(void)
{
    GPIOB->BSRR = (1u << DIS) | (1u << (EN + 16));
    if (pwm_initialized) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }
    bridge_enabled = false;
}

void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);

static void fatal_stop(void)
{
    __disable_irq();
    board_motor_stop();
    GPIOB->BSRR = 1u << (HEARTBEAT + 16);
    for (;;) {
        __WFI();
    }
}

void NMI_Handler(void)
{
    RCC->CIR = RCC_CIR_CSSC;
    fatal_stop();
}

void HardFault_Handler(void) { fatal_stop(); }
void MemManage_Handler(void) { fatal_stop(); }
void BusFault_Handler(void) { fatal_stop(); }
void UsageFault_Handler(void) { fatal_stop(); }

static bool clocks_init(void)
{
    RCC->CR |= RCC_CR_HSEON;
    if (!wait_until(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 220000u)) {
        return false;
    }
    FLASH->ACR = FLASH_ACR_LATENCY_2WS | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV2;
    /* HSE 8 MHz / M8 * N256 / P4. PLL USB output is unused. */
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE | 8u | (256u << 6) | (1u << 16) |
                   (4u << 24) | (2u << 28);
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_until(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, 220000u)) {
        return false;
    }
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    if (!wait_until(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL, 220000u)) {
        return false;
    }
    RCC->CR |= RCC_CR_CSSON;
    SystemCoreClock = SYS_HZ;
    return true;
}

static void adc_trigger(void)
{
    DMA2->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 |
                  DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;
    ADC1->SR = 0;
    DMA2_Stream0->NDTR = ADC_COUNT;
    DMA2_Stream0->CR |= DMA_SxCR_EN;
    ADC1->CR2 |= ADC_CR2_SWSTART;
}

static void adc_init(void)
{
    pin_mode(GPIOA, 0, 3, 0);
    pin_mode(GPIOA, 1, 3, 0);
    pin_mode(GPIOA, 4, 3, 0);
    pin_mode(GPIOC, 0, 3, 0);
    pin_mode(GPIOC, 1, 3, 0);
    pin_mode(GPIOC, 2, 3, 0);
    pin_mode(GPIOC, 4, 3, 0);
    DMA2_Stream0->PAR = (uint32_t)(uintptr_t)&ADC1->DR;
    DMA2_Stream0->M0AR = (uint32_t)(uintptr_t)scan;
    DMA2_Stream0->CR = DMA_SxCR_MINC | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 | DMA_SxCR_PL_1;
    ADC123_COMMON->CCR = ADC_CCR_ADCPRE_0;  /* APB2 / 4. */
    ADC1->SMPR1 = (4u << 0) | (4u << 3) | (4u << 6) | (4u << 12); /* 84 cycles. */
    ADC1->SMPR2 = (4u << 0) | (4u << 3) | (4u << 12);
    ADC1->SQR1 = ((uint32_t)ADC_COUNT - 1u) << 20;
    ADC1->SQR2 = 14u;
    ADC1->SQR3 = (1u << 5) | (10u << 10) | (11u << 15) | (4u << 20) | (12u << 25);
    ADC1->CR1 = ADC_CR1_SCAN;
    ADC1->CR2 = ADC_CR2_DMA | ADC_CR2_DDS | ADC_CR2_ADON;
    /* The first control tick waits >= 1 ms after ADON for ADC stabilization. */
}

static void pwm_init(void)
{
    TIM1->PSC = 0;
    TIM1->ARR = PWM_PERIOD - 1u;
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCMR1 = (6u << 4) | (6u << 12) | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->BDTR = TIM_BDTR_BKE | TIM_BDTR_OSSI | TIM_BDTR_OSSR; /* BKIN active low, AOE off. */
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_URS | TIM_CR1_CEN;
    TIM1->EGR = TIM_EGR_UG;
    pin_af(GPIOA, 8, 1, 2);
    pin_af(GPIOA, 9, 1, 2);
    pin_af(GPIOB, PERMIT, 1, 2);
    pwm_initialized = true;
}

static bool can_init(void)
{
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_NART | CAN_MCR_ABOM | CAN_MCR_RFLM;
    if (!wait_until(&CAN1->MSR, CAN_MSR_INAK, CAN_MSR_INAK, 100000u)) {
        return false;
    }
    CAN1->BTR = 3u | (11u << 16) | (2u << 20);
    CAN1->FMR = CAN_FMR_FINIT | (14u << 8);
    CAN1->FA1R = 0;
    CAN1->FM1R = 0;
    CAN1->FS1R = 1;
    CAN1->FFA1R = 0;
    CAN1->sFilterRegister[0].FR1 = (uint32_t)DBW_CAN_CMD << 21;
    CAN1->sFilterRegister[0].FR2 = (UINT32_C(0x7ff) << 21) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN1->FA1R = 1;
    CAN1->FMR &= ~CAN_FMR_FINIT;
    pin_af(GPIOB, 8, 9, 1);
    pin_af(GPIOB, 9, 9, 0);
    CAN1->MCR &= ~CAN_MCR_INRQ;
    /* Synchronization requires recessive bus. Readiness is checked in the loop. */
    return true;
}

bool board_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN |
                   RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;
    board_motor_stop();
    GPIOB->BSRR = 1u << (HEARTBEAT + 16);
    pin_mode(GPIOB, EN, 1, 2);
    pin_mode(GPIOB, DIS, 1, 1);
    pin_mode(GPIOB, HEARTBEAT, 1, 2);
    pin_mode(GPIOB, SF, 0, 2);             /* External open-drain SF pull-up is required. */
    pin_mode(GPIOB, RUN, 0, 1);
    pin_mode(GPIOB, BENCH, 0, 1);
    pin_mode(GPIOB, BRAKE_RELEASED, 0, 2);
    GPIOC->BSRR = 1u << FRAM_CS;
    pin_mode(GPIOC, FRAM_CS, 1, 1);
    if (!clocks_init()) {
        return false;
    }
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN | RCC_APB1ENR_CAN1EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SPI1EN;
    (void)RCC->APB2ENR;
    adc_init();
    pwm_init();
    pin_af(GPIOA, 5, 5, 0);
    pin_af(GPIOA, 6, 5, 2);
    pin_af(GPIOA, 7, 5, 0);
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_BR_1 | SPI_CR1_BR_0 |
                SPI_CR1_SPE; /* SPI 4 MHz, mode 0. */
    pin_af(GPIOA, 2, 7, 1);
    pin_af(GPIOA, 3, 7, 1);
    USART2->BRR = (APB1_HZ + 57600u) / 115200u;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART2_IRQn, 5);
    NVIC_EnableIRQ(USART2_IRQn);
    if (!can_init() || SysTick_Config(SYS_HZ / 1000u) != 0) {
        return false;
    }
    NVIC_SetPriority(SysTick_IRQn, 1);
    return true;
}

bool board_watchdog_reset(void)
{
    bool fired = (RCC->CSR & RCC_CSR_IWDGRSTF) != 0;
    RCC->CSR |= RCC_CSR_RMVF;
    return fired;
}

void board_watchdog_start(void)
{
    IWDG->KR = 0xcccc;
    IWDG->KR = 0x5555;
    IWDG->PR = 3; /* 32. */
    IWDG->RLR = 79;
    if (!wait_until(&IWDG->SR, IWDG_SR_PVU | IWDG_SR_RVU, 0, 150000u)) {
        fatal_stop();
    }
    IWDG->KR = 0xaaaa;
}

void board_heartbeat(bool feed)
{
    if (feed) {
        IWDG->KR = 0xaaaa;
        GPIOB->BSRR = 1u << (HEARTBEAT + ((GPIOB->ODR & (1u << HEARTBEAT)) ? 16u : 0u));
    } else {
        GPIOB->BSRR = 1u << (HEARTBEAT + 16);
    }
}

void SysTick_Handler(void)
{
    ++milliseconds;
}

uint32_t board_time(void)
{
    return milliseconds;
}

void board_wait(uint32_t previous)
{
    __disable_irq();
    if (previous == milliseconds) {
        __DSB();
        __WFI();
    }
    __enable_irq();
}

void board_inputs(DbwInputs *in)
{
    uint32_t status = DMA2->LISR;
    const uint32_t dma_errors = DMA_LISR_TEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_FEIF0;
    in->adc_ok = (status & DMA_LISR_TCIF0) != 0 && !(status & dma_errors) &&
                 !(ADC1->SR & ADC_SR_OVR) && !(DMA2_Stream0->CR & DMA_SxCR_EN);
    if (in->adc_ok) {
        __DMB();
        for (unsigned i = 0; i < ADC_COUNT; ++i) {
            last_scan[i] = scan[i];
        }
    }
    if (!(DMA2_Stream0->CR & DMA_SxCR_EN)) {
        adc_trigger();
    }
    for (unsigned i = 0; i < 4; ++i) {
        in->raw[i] = last_scan[i];
    }
    in->current = last_scan[4];
    in->reference[0] = last_scan[5];
    in->reference[1] = last_scan[6];
    uint32_t pins = GPIOB->IDR;
    in->permit = (pins & (1u << PERMIT)) != 0;
    in->run = (pins & (1u << RUN)) == 0;
    in->bench = (pins & (1u << BENCH)) == 0;
    in->brake_released = (pins & (1u << BRAKE_RELEASED)) != 0;
#if DBW_ENABLE_MOTOR
    in->bridge_fault = bridge_trip || (bridge_enabled &&
        (!(TIM1->BDTR & TIM_BDTR_MOE) || (TIM1->SR & TIM_SR_BIF) ||
         (board_time() - bridge_started >= 2u && !(pins & (1u << SF)))));
#else
    in->bridge_fault = false;
#endif
}

bool board_motor(bool enabled, int16_t duty)
{
#if DBW_ENABLE_MOTOR
    if (!enabled) {
        board_motor_stop();
        last_direction = 0;
        bridge_trip = false;
        return false;
    }
    if (!pb_high(PERMIT) || !pb_high(BRAKE_RELEASED) ||
        (bridge_enabled && (!(TIM1->BDTR & TIM_BDTR_MOE) || (TIM1->SR & TIM_SR_BIF)))) {
        bridge_trip = true;
        board_motor_stop();
        last_direction = 0;
        return false;
    }
    int8_t direction = duty > 0 ? 1 : (duty < 0 ? -1 : 0);
    uint32_t ticks = (uint32_t)(duty < 0 ? -duty : duty) * (PWM_PERIOD / DBW_SCALE);
    if (bridge_enabled && direction && last_direction && direction != last_direction) {
        /* Force coast for at least one control interval on reversal. */
        board_motor_stop();
        last_direction = 0;
        return false;
    }
    TIM1->CCR1 = direction > 0 ? ticks : 0;
    TIM1->CCR2 = direction < 0 ? ticks : 0;
    if (direction) {
        last_direction = direction;
    }
    if (!bridge_enabled) {
        TIM1->EGR = TIM_EGR_UG;
        TIM1->SR = (uint32_t)~(uint32_t)TIM_SR_BIF;
        TIM1->BDTR |= TIM_BDTR_MOE;
        if (!(TIM1->BDTR & TIM_BDTR_MOE) || (TIM1->SR & TIM_SR_BIF) ||
            !pb_high(PERMIT) || !pb_high(BRAKE_RELEASED)) {
            bridge_trip = true;
            board_motor_stop();
            return false;
        }
        GPIOB->BSRR = (1u << EN) | (1u << (DIS + 16));
        bridge_started = board_time();
        bridge_enabled = true;
    }
    return true;
#else
    (void)enabled;
    (void)duty;
    board_motor_stop();
    return false;
#endif
}

bool board_can_receive(DbwCan *can, uint32_t now)
{
    bool clean = (CAN1->ESR & CAN_ESR_BOFF) == 0 &&
                 (CAN1->MSR & CAN_MSR_INAK) == 0 && !(CAN1->RF0R & CAN_RF0R_FOVR0);
    for (unsigned i = 0; i < 3 && (CAN1->RF0R & CAN_RF0R_FMP0); ++i) {
        const CAN_FIFOMailBox_TypeDef *mb = &CAN1->sFIFOMailBox[0];
        uint32_t id = mb->RIR;
        uint32_t size = mb->RDTR & CAN_RDT0R_DLC;
        uint8_t data[8];
        dbw_put32(data, mb->RDLR);
        dbw_put32(data + 4, mb->RDHR);
        /* W1C RFOM only. Preserve overrun until checked below. */
        CAN1->RF0R = CAN_RF0R_RFOM0;
        if (size != 8 || (id & ((UINT32_C(0x7ff) << 21) | CAN_RI0R_IDE | CAN_RI0R_RTR))
                         != (uint32_t)DBW_CAN_CMD << 21 ||
            !dbw_can_command(can, data, now)) {
            clean = false;
        }
    }
    if (CAN1->RF0R & CAN_RF0R_FOVR0) {
        CAN1->RF0R = CAN_RF0R_FOVR0;
        clean = false;
    }
    if (!clean) {
        can->good = 0;
        can->enabled = false;
    }
    return clean;
}

static void can_send(uint16_t id, const uint8_t data[8])
{
    unsigned mb = (CAN1->TSR >> 24) & 3u;
    if (mb >= 3 || !(CAN1->TSR & (CAN_TSR_TME0 << mb))) {
        return;
    }
    CAN_TxMailBox_TypeDef *tx = &CAN1->sTxMailBox[mb];
    tx->TDTR = 8;
    tx->TDLR = dbw_get32(data);
    tx->TDHR = dbw_get32(data + 4);
    tx->TIR = ((uint32_t)id << 21) | CAN_TI0R_TXRQ;
}

void board_can_send(const Dbw *dbw, uint8_t counter)
{
    uint8_t state[8], diag[8];
    dbw_can_feedback(dbw, counter, state, diag);
    can_send(DBW_CAN_STATE, state);
    can_send(DBW_CAN_DIAG, diag);
}

static bool spi_byte(uint8_t byte, uint8_t *received)
{
    if (!wait_until(&SPI1->SR, SPI_SR_TXE, SPI_SR_TXE, 128)) {
        return false;
    }
    *(volatile uint8_t *)&SPI1->DR = byte;
    if (!wait_until(&SPI1->SR, SPI_SR_RXNE, SPI_SR_RXNE, 128)) {
        return false;
    }
    *received = *(volatile uint8_t *)&SPI1->DR;
    return true;
}

static bool fram_transaction(uint8_t command, bool addressed, uint16_t address,
                             uint8_t *rx, const uint8_t *tx, size_t length)
{
    uint8_t received;
    GPIOC->BSRR = 1u << (FRAM_CS + 16);
    bool ok = spi_byte(command, &received);
    if (ok && addressed) {
        ok = spi_byte((uint8_t)(address >> 8), &received) &&
             spi_byte((uint8_t)address, &received);
    }
    for (size_t i = 0; ok && i < length; ++i) {
        ok = spi_byte(tx != NULL ? tx[i] : 0, &received);
        if (ok && rx != NULL) {
            rx[i] = received;
        }
    }
    ok = wait_until(&SPI1->SR, SPI_SR_BSY, 0, 128) && ok;
    GPIOC->BSRR = 1u << FRAM_CS;
    return ok;
}

bool board_fram_detect(void)
{
    static const uint8_t id[8] = {0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0xc2, 0x22};
    uint8_t received[9];
    fram_present = fram_transaction(0x9f, false, 0, received, NULL, sizeof received) &&
                   memcmp(id, received, sizeof id) == 0 && (received[8] & 0xc7u) == 0;
    return fram_present;
}

bool board_fram_read(void *context, uint16_t address, uint8_t *data, size_t length)
{
    (void)context;
    return fram_present && fram_transaction(0x03, true, address, data, NULL, length);
}

bool board_fram_write(void *context, uint16_t address, const uint8_t *data, size_t length)
{
    (void)context;
    return fram_present && fram_transaction(0x06, false, 0, NULL, NULL, 0) &&
           fram_transaction(0x02, true, address, NULL, data, length);
}

void USART2_IRQHandler(void)
{
    uint32_t status = USART2->SR;
    const uint32_t errors = USART_SR_NE | USART_SR_FE | USART_SR_ORE;
    if (status & (USART_SR_RXNE | errors)) {
        uint8_t byte = (uint8_t)USART2->DR;
        uint8_t next = (uint8_t)((rx_head + 1u) & UART_MASK);
        if ((status & errors) || next == rx_tail) {
            uart_error = true;
        } else {
            rx_data[rx_head] = byte;
            __DMB();
            rx_head = next;
        }
    }
    if ((status & USART_SR_TXE) && (USART2->CR1 & USART_CR1_TXEIE)) {
        if (tx_tail == tx_head) {
            USART2->CR1 &= ~USART_CR1_TXEIE;
        } else {
            USART2->DR = tx_data[tx_tail];
            tx_tail = (uint8_t)((tx_tail + 1u) & UART_MASK);
        }
    }
}

bool board_uart_read(uint8_t *byte)
{
    if (rx_tail == rx_head || uart_error) {
        return false;
    }
    __DMB();
    *byte = rx_data[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1u) & UART_MASK);
    return true;
}

bool board_uart_error(void)
{
    __disable_irq();
    bool failed = uart_error;
    if (failed) {
        rx_tail = rx_head;
        uart_error = false;
    }
    __enable_irq();
    return failed;
}

bool board_uart_send(const uint8_t *data, size_t length)
{
    uint8_t head = tx_head;
    unsigned free = ((unsigned)tx_tail - head - 1u) & UART_MASK;
    if (length > free) {
        return false;
    }
    for (size_t i = 0; i < length; ++i) {
        tx_data[head] = data[i];
        head = (uint8_t)((head + 1u) & UART_MASK);
    }
    __disable_irq();
    __DMB();
    tx_head = head;
    USART2->CR1 |= USART_CR1_TXEIE;
    __enable_irq();
    return true;
}
