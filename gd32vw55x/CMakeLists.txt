# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(
  include
  riscv/include
  riscv/nmsis
  standard_peripheral/include
)

zephyr_compile_definitions(GD32VW553)

zephyr_library_named(hal_gigadevice)
zephyr_library_sources(
  riscv/source/system_gd32vw55x.c
  standard_peripheral/source/gd32vw55x_rcu.c
)
zephyr_library_sources_ifdef(CONFIG_USE_GD32_GPIO
  standard_peripheral/source/gd32vw55x_gpio.c
)
zephyr_library_sources_ifdef(CONFIG_USE_GD32_USART
  standard_peripheral/source/gd32vw55x_usart.c
)
