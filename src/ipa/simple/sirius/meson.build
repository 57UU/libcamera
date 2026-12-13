# SPDX-License-Identifier: CC0-1.0
sirius_ipa = static_library('sirius-ipa', ['chromatix.cpp', 'meter.cpp'],
                            cpp_args : ['-fvisibility=hidden'])
sirius_ipa_dep = declare_dependency(link_with : sirius_ipa,
                                    include_directories : include_directories('.'))
