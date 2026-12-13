# SPDX-License-Identifier: CC0-1.0

libcamera_internal_sources += files([
    'simple.cpp',
])

if get_option('sirius')
    subdir('sirius')
    libcamera_deps += [sirius_photo_dep]
    libcamera_internal_sources += files('sirius_still.cpp', 'sirius_af.cpp')
endif
