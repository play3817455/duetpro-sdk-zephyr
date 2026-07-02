#
# Copyright (c) 2019 Nordic Semiconductor
#
# SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
#

zephyr_library()

zephyr_library_sources(ft3438.c)

#zephyr_library_sources_ifdef(CONFIG_SENSOR_ASYNC_API ft3438_rtio.c ft3438_decoder.c)
#zephyr_library_sources_ifdef(CONFIG_FT3438_STREAM ft3438_stream.c ft3438_decoder.c)
