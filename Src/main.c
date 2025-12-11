#include "stm32l476xx.h"
#include <stdint.h>							// header file for integers like uint8_t

static volatile int active = 0;   			// 0 = sleep 1 = active
static volatile uint32_t adc_result = 0;    // ADC conversion result

#define MOISTURE_WET_ADC   1650U			// Very wet conversion value
#define MOISTURE_DRY_ADC   3500U			// Very dry conversion value

// 7-segment display (1 = LED on)
static const uint8_t display[10] = {
    0b00111111, // 0 - a,b,c,d,e,f are on and g is off to create a 0 on LED
    0b00000110, // 1
    0b01011011, // 2
    0b01001111, // 3
    0b01100110, // 4
    0b01101101, // 5
    0b01111101, // 6
    0b00000111, // 7
    0b01111111, // 8
    0b01101111  // 9
};

void configure_Display_pins(void);
void configure_Button_pins(void);
void configure_EXTI(void);
void ADC1_Wakeup(void);
void ADC_Common_Configuration(void);
void ADC_Pin_Init(void);
void ADC_Init(void);
uint16_t ADC1_Read(void);
static void clear_display(void);
static void set_display(uint8_t pattern);
static void display_digit(uint8_t digit);
static void measure_and_display(void);
uint8_t moisture_to_level(uint16_t raw);

// GPIO configuration for 7-segment display on GPIOA
void configure_Display_pins(void) {
    // 1.Enable clock for GPIOA registers
	RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    // 2.Clear MODER bits (00) for PA5,6,7,8,9,11,12
    GPIOA->MODER &= ~(3UL << (2*5));   // PA5
    GPIOA->MODER &= ~(3UL << (2*6));   // PA6
    GPIOA->MODER &= ~(3UL << (2*7));   // PA7
    GPIOA->MODER &= ~(3UL << (2*8));   // PA8
    GPIOA->MODER &= ~(3UL << (2*9));   // PA9
    GPIOA->MODER &= ~(3UL << (2*11));  // PA11
    GPIOA->MODER &= ~(3UL << (2*12));  // PA12
    // 3.Set mode to output (01) for PA5,6,7,8,9,11,12
    GPIOA->MODER |=  (1UL << (2*5));   // PA5
    GPIOA->MODER |=  (1UL << (2*6));   // PA6
    GPIOA->MODER |=  (1UL << (2*7));   // PA7
    GPIOA->MODER |=  (1UL << (2*8));   // PA8
    GPIOA->MODER |=  (1UL << (2*9));   // PA9
    GPIOA->MODER |=  (1UL << (2*11));  // PA11
    GPIOA->MODER |=  (1UL << (2*12));  // PA12
    // 4. Output type = push-pull (0)
    GPIOA->OTYPER &= ~(1UL << 5);      // PA5
    GPIOA->OTYPER &= ~(1UL << 6);      // PA6
    GPIOA->OTYPER &= ~(1UL << 7);      // PA7
    GPIOA->OTYPER &= ~(1UL << 8);      // PA8
    GPIOA->OTYPER &= ~(1UL << 9);      // PA9
    GPIOA->OTYPER &= ~(1UL << 11);     // PA11
    GPIOA->OTYPER &= ~(1UL << 12);     // PA12
    // 5. No pull-up / pull-down (00)
    GPIOA->PUPDR &= ~(3UL << (2*5));   // PA5
    GPIOA->PUPDR &= ~(3UL << (2*6));   // PA6
    GPIOA->PUPDR &= ~(3UL << (2*7));   // PA7
    GPIOA->PUPDR &= ~(3UL << (2*8));   // PA8
    GPIOA->PUPDR &= ~(3UL << (2*9));   // PA9
    GPIOA->PUPDR &= ~(3UL << (2*11));  // PA11
    GPIOA->PUPDR &= ~(3UL << (2*12));  // PA12
    // All segments off at start
    clear_display();					// turn off all segments on LED
}

//Clear all parts of LED display
static void clear_display(void) {
    GPIOA->ODR &= ~(1UL << 5);   // PA5				// all segments low, 0 = off
    GPIOA->ODR &= ~(1UL << 6);   // PA6
    GPIOA->ODR &= ~(1UL << 7);   // PA7
    GPIOA->ODR &= ~(1UL << 8);   // PA8
    GPIOA->ODR &= ~(1UL << 9);   // PA9
    GPIOA->ODR &= ~(1UL << 11);  // PA11
    GPIOA->ODR &= ~(1UL << 12);  // PA12
}

// a,b,c,d,e,f,g - PA5,PA6,PA7,PA8,PA9,PA11,PA12
static void set_display(uint8_t pattern) {
    // First turn off all segments
    clear_display();
    // 1 = turn on segment for display, each if checks if that bit = 1
    if (pattern & 0x01) GPIOA->ODR |= (1UL << 5);   // bit0 - PA5  -a
    if (pattern & 0x02) GPIOA->ODR |= (1UL << 6);   // bit1 - PA6  -b
    if (pattern & 0x04) GPIOA->ODR |= (1UL << 7);   // bit2 - PA7  -c
    if (pattern & 0x08) GPIOA->ODR |= (1UL << 8);   // bit3 - PA8  -d
    if (pattern & 0x10) GPIOA->ODR |= (1UL << 9);   // bit4 - PA9  -e
    if (pattern & 0x20) GPIOA->ODR |= (1UL << 11);  // bit5 - PA11 -f
    if (pattern & 0x40) GPIOA->ODR |= (1UL << 12);  // bit6 - PA12 -g
}

// Show a single digit (0-9) on the display
static void display_digit(uint8_t digit) {
    if (digit > 9) digit = 9; 	   // anything greater than 9 is forced to 9 to prevent error
    set_display(display[digit]);   // refer to to display table above
}

// Button set up for PC2(SW1-Positive) and PC3(SW2-Negative)
// SW1 toggles active mode, SW2 forces a new measurement
void configure_Button_pins(void) {
    // 1.Enable clock for GPIOC
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN;
    // SW1 set up: PC2 input, no pull
    GPIOC->MODER &= ~(3UL << (2*2));  // input(00)
    GPIOC->PUPDR &= ~(3UL << (2*2));  // no pull up, no pull down(00)
    // SW2 set up: PC3 input, no pull
    GPIOC->MODER &= ~(3UL << (2*3));  // input(00)
    GPIOC->PUPDR &= ~(3UL << (2*3));  // no pull up, no pull down(00)
}

// Connect SW to EXTI so pressing triggers interrupt
void configure_EXTI(void) {
    // 1.Enable NVIC interrupts for EXTI2 and EXTI3
    NVIC_EnableIRQ(EXTI2_IRQn); //PC2 EXTI2 IRQHandler
    NVIC_EnableIRQ(EXTI3_IRQn); //PC3 EXTI3 IRQHandler
    // 2.Enable SYSCFG clock
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;

    // EXTI2 on PC2 positive logic, trigger rising edge
    SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI2; 	 //clear EXTI2
    SYSCFG->EXTICR[0] |=  SYSCFG_EXTICR1_EXTI2_PC;   //connect EXTI2 to PC2
    EXTI->IMR1  |=  (1UL<<2);  						 // unmask to allow interrupt
    EXTI->RTSR1 |=  (1UL<<2);  						 // rising edge enabled
    EXTI->FTSR1 &= ~(1UL<<2);  						 // falling edge disabled

    // EXTI3 on PC3 negative logic, trigger on falling edge
    SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI3; 	 //clear EXTI3
    SYSCFG->EXTICR[0] |=  SYSCFG_EXTICR1_EXTI3_PC; 	 //connect EXTI3 to PC3
    EXTI->IMR1  |=  (1UL<<3); 						 // unmask to allow interrupt
    EXTI->RTSR1 &= ~(1UL<<3);  						 // rising edge disabled
    EXTI->FTSR1 |=  (1UL<<3);  						 // falling edge enabled
}

// SW1 (PC2, rising edge) - toggle active
void EXTI2_IRQHandler(void) {
    if ((EXTI->PR1 & EXTI_PR1_PIF2) == EXTI_PR1_PIF2) { //Pending Register (PR): Check if the interrupt is triggered by EXTI2
        EXTI->PR1 = (1UL << 2);    						// cleared by writing a 1 to this bit
        active ^= 1;        							// toggle 0 or 1, XOR toggles 0 to 1 and 1 to 0
        if (active) { 									// system wakes up(1) and take one reading
        	 measure_and_display();						// display current value
        } else { 										// turn off(0)
            clear_display();							// turn off display
        }
    }
}

// SW2 (PC3, falling edge) - force measurement
void EXTI3_IRQHandler(void) {
    if ((EXTI->PR1 & EXTI_PR1_PIF3) == EXTI_PR1_PIF3) { // Pending Register (PR): Check if the interrupt is triggered by EXTI3
        EXTI->PR1 = (1UL << 3);    						// cleared by writing a 1 to this bit
        if (active) { 									// if EXTI2 is active and SW2 is pressed take measurement, if EXTI2 is off ignore SW2
        	 measure_and_display(); 					// display current value
        }
    }
}

void ADC1_Wakeup(void) { 											// wake up ADC1 from deep-power-down and enable regulator
    int delay;
    // 1.Exit deep power-down mode: DEEPPWD = 0
    ADC1->CR &= ~ADC_CR_DEEPPWD;									// clearing bit wakes up ADC1 from deep power down
    // 2.Enable ADC internal voltage regulator: ADVREGEN = 1
    ADC1->CR |= ADC_CR_ADVREGEN;									// turns on analog voltage regulator for ADC
    // 3.Wait for regulator start up
    delay = 20 * (4000000 / 1000000); 								// 20us delay for ADC voltage regulator to stabilize
    while (delay != 0) {
        delay--;
    }
}

// Configure ADC common registers
void ADC_Common_Configuration(void) {
    // 1.Select ADC input clock - CKMODE[1:0]
    ADC123_COMMON->CCR &= ~ADC_CCR_CKMODE;  						 // clear CKMODE 00
    ADC123_COMMON->CCR |=  ADC_CCR_CKMODE_0;						 // 01 = HCLK/1 synchronous clock mode
    // 2.ADC prescaler PRESC[3:0] = 0000 no division
    ADC123_COMMON->CCR &= ~ADC_CCR_PRESC;							 // ADC clockl runs at full HCLK speed
    // 3.Dual mode - DUAL[4:0] = 00000 independent mode
    ADC123_COMMON->CCR &= ~ADC_CCR_DUAL;							 // only using ADC1, independent mode required
}

// Configure PA1 as ADC input ADC1 - channel 6
void ADC_Pin_Init(void) {
    // 1.Enable clock of GPIOA
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    // 2.PA1 as analog mode 11
    GPIOA->MODER &= ~(3UL << (2*1));   								// clear mode bits 00
    GPIOA->MODER |=  (3UL << (2*1));   								// analog mode 11
    // 3.Connect analog switch for PA1 to ADC input
    GPIOA->ASCR  |= (1UL << 1);        								// connect PA1 analog switch control resgister
}

// Initialize ADC1 for single-ended channel 6 (PA1)
void ADC_Init(void) {
    // 1.ADC1 is disabled before config (ADEN = 0)
    ADC1->CR &= ~ADC_CR_ADEN;										// cant change ADC registers while ADEN = 1
    // 2.Enable ADC1 clock
    RCC->AHB2ENR |= RCC_AHB2ENR_ADCEN;
    // 3.Configure ADC common registers
    ADC_Common_Configuration();										// run ADC settings
    // 4.Wake up ADC1 from deep power down and enable regulator
    ADC1_Wakeup();													// wake ADC1 and enable voltage regulator
    // 5.Single-ended mode for channel 6 (PA1)
    ADC1->DIFSEL &= ~ADC_DIFSEL_DIFSEL_6;  							// clears bit to configure 0 = single-ended, moisture sensor output single ended voltage
    // 6.Start ADC1 calibration
    ADC1->CR |= ADC_CR_ADCAL;										// calibration must be done after selecting single ended mode
    while ((ADC1->CR & ADC_CR_ADCAL) == ADC_CR_ADCAL) {				// wait until calibration complete, ADC isnt usable until calibration is complete
    }
    // 7.Configure ADC input pin PA1 ADC1_IN6
    ADC_Pin_Init();													// set PA1 to analog and connect analog switch
    // 8.Configure ADC resolution and alignment
    ADC1->CFGR &= ~ADC_CFGR_RES;    								// 12-bit resolution - 0-4095
    ADC1->CFGR &= ~ADC_CFGR_ALIGN;  								// aligns data - 0 = right alignment
    // 9.Configure regular sequence in SQR1:
    ADC1->SQR1 &= ~ADC_SQR1_L;    									// L[3:0] = 0000 - 1 conversion at a time
    ADC1->SQR1 &= ~ADC_SQR1_SQ1;     								// SQ1[4:0] clear SQ1 to reset 00000
    ADC1->SQR1 |=  (6U << 6);       								// first conversation uses channel 6 PA1
    // 10.Single conversion mode CONT = 0
    ADC1->CFGR &= ~ADC_CFGR_CONT;									// turn off continuous mode - single conversation only
    // 11.Software trigger only EXTEN = 00
    ADC1->CFGR &= ~ADC_CFGR_EXTEN;									// no external hardware trigger - 00 = software trigger only
    // 12.Enable ADC1 and wait until ready
    ADC1->CR  |= ADC_CR_ADEN;               						// enable ADC1 - ADEN = 1
    while ((ADC1->ISR & ADC_ISR_ADRDY) == 0U) {						// wait until ADC ready - ADRDY = ADC ready flag, cant start conversion until ADRDY = 1
    }
}

uint16_t ADC1_Read(void) {
    //1. Start regular conversion
    ADC1->CR |= ADC_CR_ADSTART;										// start single ADC conversion
    //2. Wait for end of conversion EOC
    while ((ADC1->ISR & ADC_ISR_EOC) == 0U) {						// wait until EOC flag becomes 1
    }
    //3. Read result from data register
    adc_result = ADC1->DR;											// read 12 bit result from register, save to global variable
    return (uint16_t)adc_result;									// return
}

uint8_t moisture_to_level(uint16_t raw) {
	if (raw < MOISTURE_WET_ADC) raw = MOISTURE_WET_ADC;					// sets the range for the wet and dry values so there wont be values outside of it
	if (raw > MOISTURE_DRY_ADC) raw = MOISTURE_DRY_ADC;					// causing an error and producing an unwanted value
	uint32_t range = (uint32_t)(MOISTURE_DRY_ADC - MOISTURE_WET_ADC);	// range - size of interval between wet and dry
	uint32_t pos   = (uint32_t)(raw - MOISTURE_WET_ADC);   				// pos - how far raw is from the wet value 0 = wet, range = dry
	uint32_t level = (pos * 9U) / range + 1U;							// sets range from 1-10, 1 is wet 10 is dry
	if (level < 1U)  level = 1U;										// never less than 1
	if (level > 10U) level = 10U;										// never greater than 10
	return (uint8_t)level;												// returns value 1-10 as an 8 bit integer
}

// Measure soil moisture and show as 1..10 on the 7-seg
static void measure_and_display(void) {
	if (!active) return;   												// only display when in active mode, if not active, exits and does nothing
	uint16_t raw  = ADC1_Read();										// returns a 12 bit ADC value (0-4095) low - wet, high - dry
	uint8_t  lvl  = moisture_to_level(raw);								// covert to levels 1 - 10, 1 - wet 10 -dry
	uint8_t digit = (lvl > 9) ? 9 : lvl; 								// digit 1 - 9, caps at 9 since only 1 digit
	display_digit(digit);												// display number on LED
}

int main(void) {

    configure_Display_pins();   										// PA5,6,7,8,9,11,12 as outputs
    configure_Button_pins();    										// PC2, PC3 as inputs no pull up/no pull down
    configure_EXTI();          											// EXTI2/3 for buttons EXTI2 - rising EXTI3 - falling
    ADC_Init();                 										// set up ADC for PA1 (channel 6) to read analog voltage
 // Clear any pending EXTI flags at startup
    EXTI->PR1 = (1UL << 2);   											// clear EXTI2 pending flag
    EXTI->PR1 = (1UL << 3);   											// clear EXTI3 pending flag
    active = 0;               											// start in sleep mode until SW1 is pressed
    clear_display();          											// all segments off on start up
    while (1) {
 // Always sleep. We wake on EXTI2/EXTI3 interrupts.
        __WFI();														// wait for interrupt
    }
}
