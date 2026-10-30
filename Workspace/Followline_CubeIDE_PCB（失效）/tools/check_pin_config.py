"""Check PCB pin allocation against CubeMX and the compiled header/driver mapping."""
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
ioc = dict(line.split("=", 1) for line in (root / "Followline.ioc").read_text().splitlines()
           if "=" in line and not line.startswith("#"))
expected = {
    "MOTOR_L_PWM": ("PE9", "S_TIM1_CH1"), "MOTOR_R_PWM": ("PE11", "S_TIM1_CH2"),
    "MOTOR_L_IN1": ("PD0", "GPIO_Output"), "MOTOR_L_IN2": ("PD1", "GPIO_Output"),
    "MOTOR_R_IN1": ("PD2", "GPIO_Output"), "MOTOR_R_IN2": ("PD3", "GPIO_Output"),
    "MOTOR_STBY": ("PD4", "GPIO_Output"),
    "ENC_L_A": ("PA0-WKUP", "S_TIM2_CH1_ETR"), "ENC_L_B": ("PA1", "S_TIM2_CH2"),
    "ENC_R_A": ("PB4", "S_TIM3_CH1"), "ENC_R_B": ("PB5", "S_TIM3_CH2"),
    "STEP_PULSE": ("PE6", "S_TIM9_CH2"), "STEP_DIR": ("PE4", "GPIO_Output"),
    "STEP_EN": ("PE2", "GPIO_Output"),
    "ENC_STEP_A": ("PB6", "S_TIM4_CH1"), "ENC_STEP_B": ("PB7", "S_TIM4_CH2"),
    "ENC_STEP_ABS_PWM": ("PC6", "S_TIM8_CH1"), "ENC_STEP_Z": ("PG5", "GPXTI5"),
    "GRAY_OUT": ("PF3", "GPIO_Input"), "GRAY_AD0": ("PF5", "GPIO_Output"),
    "GRAY_AD1": ("PF6", "GPIO_Output"), "GRAY_AD2": ("PF4", "GPIO_Output"),
    "VISION_SCL": ("PF1", "I2C2_SCL"), "VISION_SDA": ("PF0", "I2C2_SDA"),
    "OLED_SCL": ("PB8", "I2C1_SCL"), "OLED_SDA": ("PB9", "I2C1_SDA"),
    "KEY_START": ("PG0", "GPIO_Input"), "KEY_MODE": ("PG1", "GPIO_Input"),
    "LIMIT_HOME": ("PG3", "GPXTI3"), "LIMIT_UPPER": ("PG4", "GPXTI4"),
    "DEBUG_TX": ("PG14", "USART6_TX"), "DEBUG_RX": ("PG9", "USART6_RX"),
}
header = (root / "Core/Inc/main.h").read_text()
for label, (pin, signal) in expected.items():
    assert ioc[f"{pin}.GPIO_Label"] == label, (label, "IOC label")
    assert ioc[f"{pin}.Signal"] == signal, (label, "IOC function")
    port, number = re.match(r"P([A-G])(\d+)", pin).groups()
    assert re.search(rf"#define {label}_Pin GPIO_PIN_{number}\b", header), (label, "header pin")
    assert re.search(rf"#define {label}_GPIO_Port GPIO{port}\b", header), (label, "header port")
assert len({pin for pin, _ in expected.values()}) == 32
for pin in ["PA2", "PA3", "PA6", "PA7", "PB10", "PB11", "PC0", "PC1", "PC2", "PC3",
            "PD5", "PD6", "PE7", "PE8", "PF7", "PF8", "PF9", "PF10"]:
    assert f"{pin}.Signal" not in ioc, (pin, "should be unallocated")
assert ioc["PA13.Signal"] == "SYS_JTMS-SWDIO"
assert ioc["PA14.Signal"] == "SYS_JTCK-SWCLK"
assert int(ioc["I2C2.OwnAddress"]) == 0x12
assert int(ioc["I2C2.OwnAddress1"]) == 0x24
assert ioc["TIM1.Prescaler"] == "0" and ioc["TIM1.Period"] == "8399"
for removed in ("ADC1", "DMA", "USART2", "USART3"):
    assert removed not in [v for k, v in ioc.items() if re.fullmatch(r"Mcu.IP\d+", k)]
tim = (root / "Core/Src/tim.c").read_text()
right = tim.split("else if(tim_encoderHandle->Instance==TIM3)", 1)[1].split("else if", 1)[0]
assert "__HAL_RCC_GPIOB_CLK_ENABLE" in right and "HAL_GPIO_Init(GPIOB" in right
assert "GPIO_AF2_TIM3" in right
step_init = tim.split("void MX_TIM9_Init(void)", 1)[1].split("void HAL_TIM_Base_MspInit", 1)[0]
assert "TIM_CHANNEL_2" in step_init and "TIM_CHANNEL_1" not in step_init
step = (root / "Core/Src/stepper_test.c").read_text()
assert "#define STEP_TIMER_CHANNEL TIM_CHANNEL_2" in step
assert "TIM_CCMR1_OC2PE" in step and "TIM_CCMR1_OC1PE" not in step
assert not re.search(r"&htim9,\s*TIM_CHANNEL_1", step)
wheel = (root / "Core/Src/wheel_test.c").read_text()
assert "wheel_right_motor_sign = -1" in wheel
assert "wheel_right_pwm_trim_permille = 950U" in wheel
assert "AUTOSTART_COMMAND 5U" in wheel
print("PASS: 32 PCB application pins + SWD; free pins, AF/ports, TIM9_CH2, I2C address, wheel tuning.")
