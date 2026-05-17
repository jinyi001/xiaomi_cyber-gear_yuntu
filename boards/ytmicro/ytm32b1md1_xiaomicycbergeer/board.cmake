board_runner_args(jlink "--device=YTM32B1MD14" "--iface=swd" "--speed=4000" "--reset-after-load")

include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
