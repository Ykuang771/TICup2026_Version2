# 步进EN由PE5迁至PE2

日期：2026-10-16。用户指定将PE5改为PE2，按当前功能即步进EN换脚。

当前STEP=PE6/TIM9_CH2、DIR=PE4、EN=PE2、共地GND。原PE5释放，可作为GPIO或TIM9_CH1候选（与STEP共用时基）。编码器、电源、其他定时器与通信分配保持。

## 修改

- Followline.ioc仅迁移STEP_EN的PE5属性和Mcu.Pin7到PE2，其他配置不变。
- main.h仅将STEP_EN_Pin的GPIO_PIN_5改为GPIO_PIN_2，仍为GPIOE。
- gpio.c现有宏初始化自动对应PE2：初始输出低、推挽、无上下拉。EN极性仍按D36A核实。
- 所有当前配置表、任务/电源说明、工程README、项目枢纽及空闲资源表同步；原PE2备用SPI片选建议改PE7，避免与EN冲突。历史验证与备份保持原版本。

## 验证

41项引脚列表无重复（33应用+2SWD+6虚拟项）；.ioc除EN针脚和列表项外全部一致，main.h除EN针号外逐字一致。完整编译链接33个源文件通过，0错误0警告，见[日志](./build.log)、[构建结果](./build-result.json)、[校验](./validation.json)。新ELF为build/Followline_step_en_pe2.elf；原Debug ELF保持。

修改前文件位于before/；[差异](./changes.diff)记录本次9个文件。未修改EDA工程、未烧录、复位或访问硬件，无新增运动验收。
