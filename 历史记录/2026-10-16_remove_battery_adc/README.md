# 取消电池测压，释放PC0

日期：2026-10-16。用户明确表示不需要电池测压，取消此前未接线/未验收的PC0预留，不将未安装功能记为已有硬件。

## 当前结果

- PC0恢复未分配备用GPIO；不是自动启用的电池输入或ADC输入，后续按实际用途配置。PC0～PC3、PF7～PF10这8脚均未被当前工程占用。
- 当前32个应用GPIO+2个SWD，共34个已分配；80个未分配（包含晶振/USB等需保留或核对的脚）。
- 视觉PF1/PF0、步进PE6/PE4/PE2、左右轮及三个编码器、循迹等配置保持。

## 修改

- Followline.ioc：删除ADC1参数、PC0/ADCx_IN10分配和共享信号，移除IP列表ADC1与初始化顺序项，重排Pin/IP列表，计数为40含6虚拟项、15个IP项。
- main.h删除BATTERY_SENSE宏；main.c删除adc.h包含和MX_ADC1_Init调用；删除专用Core/Src/adc.c及Core/Inc/adc.h；HAL配置关闭HAL_ADC_MODULE_ENABLED。
- 当前构建源/对象列表同步移除Core/Src/adc，避免引用已移除源文件；旧Debug ELF未覆盖。厂商库ADC源码作为SDK保留，但模块未启用，不占用ADC1/PC0。
- 当前接线/电源表、工程README、项目枢纽和任务表移除电池检测要求，删除E04测压任务；资源盘点补入PC0并更新计数。历史备份与旧验收记录保留原描述。

## 验证

[静态校验](./validation.json)：无PC0/ADC1分配，40项引脚列表唯一；其余.ioc功能属性保持；主程序无ADC初始化，ADC HAL关闭。更新后的标准构建对象列表与独立构建一致，为32项。

[完整构建](./build.log)32个源文件编译链接通过，0错误0警告。[构建结果](./build-result.json)。新ELF：build/Followline_no_battery_adc.elf；原Debug/Followline.elf保持。before/保存所有修改/删除前文件，[差异](./changes.diff)。

未修改EDA工程、烧录、复位或访问硬件，PC0实际外部连接仍由用户PCB网表确认。
