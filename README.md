# STM32F407 项目模板

这是适用于 STM32F407 的项目模板，同时该模板使用 STM32CubeMX 生成外设的初始化代码

项目信息：

- 编译器：arm-none-eabi-gcc
- 烧录器：JLink
- 代码生成工具：[STM32CubeMX v6.15.0](https://www.st.com.cn/zh/development-tools/stm32cubemx.html)

以上工具需要预先安装，请自行下载

例程功能：GPIO 翻转，引脚：PA1

# 注意事项

- 在 STM32CubeMX 中修改了组件之后（比如添加 FreeRTOS 支持，比如将库从 HAL 更换为 LL），记得查看 Makefile 中**宏定义(C_DEFS)**的变化，并及时更新到工程中

