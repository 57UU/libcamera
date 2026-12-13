# SPDX-License-Identifier: CC0-1.0
photo_sources = files('dma.cpp', 'develop.cpp', 'pixels.c', 'autofocus.cpp')
photo_deps = [libcamera_base, sirius_ipa_dep]
photo_vk = dependency('vulkan', required : false)
photo_compiler = find_program('glslangValidator', native : true, required : false)
if photo_vk.found() and photo_compiler.found()
    config_h.set('HAVE_SIRIUS_VULKAN', 1)
    photo_sources += files('gpu.cpp')
    photo_deps += [photo_vk]
    foreach pass : ['raw', 'rgba']
        photo_sources += custom_target('photo-' + pass,
            input : pass + '.comp',
            output : 'photo_' + pass + '.h',
            command : [photo_compiler, '-V', '--vn', 'photo_' + pass, '-o', '@OUTPUT@', '@INPUT@'])
    endforeach
else
    message('Sirius Photo: CPU only (Vulkan headers or glslangValidator unavailable)')
endif

sirius_photo = static_library('sirius-photo', photo_sources,
                              dependencies : photo_deps,
                              cpp_args : ['-fvisibility=hidden'],
                              c_args : ['-fvisibility=hidden'])
sirius_photo_dep = declare_dependency(link_with : sirius_photo,
                                      dependencies : sirius_ipa_dep,
                                      include_directories : include_directories('.'))
