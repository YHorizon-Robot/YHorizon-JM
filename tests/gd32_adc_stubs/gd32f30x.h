#ifndef GD32_ADC_TEST_PLATFORM_H
#define GD32_ADC_TEST_PLATFORM_H
#include <stdint.h>

enum { RESET = 0U, SET = 1U, DISABLE = 0U, ENABLE = 1U };
enum { ADC0 = 0U, ADC1 = 1U, TIMER0 = 0U };
enum { ADC_FLAG_EOC = 1U, ADC_FLAG_EOIC = 2U };
enum { ADC_ROUTINE_CHANNEL = 0U, ADC_INSERTED_CHANNEL = 1U };
enum { ADC_INSERTED_CHANNEL_0 = 0U, ADC_INSERTED_CHANNEL_1 = 1U };
enum { ADC0_1_2_EXTTRIG_INSERTED_NONE = 0U, ADC0_1_EXTTRIG_INSERTED_T0_TRGO = 1U };
enum { ADC0_1_2_EXTTRIG_ROUTINE_NONE = 0U };
enum { ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_3 = 3U, ADC_CHANNEL_8 = 8U };
enum { ADC_SAMPLETIME_1POINT5, ADC_SAMPLETIME_55POINT5, ADC_SAMPLETIME_239POINT5 };
enum { RCU_GPIOA, RCU_GPIOB, RCU_ADC0, RCU_ADC1, RCU_CKADC_CKAPB2_DIV8 };
enum { GPIOA, GPIOB, GPIO_MODE_OUT_PP, GPIO_MODE_AIN, GPIO_OSPEED_2MHZ, GPIO_OSPEED_50MHZ };
enum { GPIO_PIN_0 = 1U, GPIO_PIN_1 = 2U, GPIO_PIN_3 = 8U };
enum { ADC_DATAALIGN_RIGHT, ADC_MODE_FREE, ADC_SCAN_MODE };
#define TIMER_CCHP_POEN (1U << 15)
extern uint32_t mock_timer_cchp;
#define TIMER_CCHP(timer) (mock_timer_cchp)

uint16_t adc_routine_data_read(uint32_t adc);
uint16_t adc_inserted_data_read(uint32_t adc, uint32_t rank);
void adc_flag_clear(uint32_t adc, uint32_t flags);
uint32_t adc_flag_get(uint32_t adc, uint32_t flags);
void adc_software_trigger_enable(uint32_t adc, uint32_t group);
void adc_external_trigger_source_config(uint32_t adc, uint32_t group, uint32_t source);

/* These initialisation-only calls have no side effects relevant to the tests. */
#define rcu_periph_clock_enable(...) ((void)0)
#define rcu_adc_clock_config(...) ((void)0)
#define gpio_bit_reset(...) ((void)0)
#define gpio_bit_set(...) ((void)0)
#define gpio_init(...) ((void)0)
#define adc_deinit(...) ((void)0)
#define adc_data_alignment_config(...) ((void)0)
#define adc_channel_length_config(...) ((void)0)
#define adc_routine_channel_config(...) ((void)0)
#define adc_external_trigger_config(...) ((void)0)
#define adc_enable(...) ((void)0)
#define adc_calibration_enable(...) ((void)0)
#define adc_mode_config(...) ((void)0)
#define adc_inserted_channel_config(...) ((void)0)
#define adc_special_function_config(...) ((void)0)
#endif
