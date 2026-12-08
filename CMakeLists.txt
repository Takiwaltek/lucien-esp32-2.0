cmake_minimum_required(VERSION 3.16)

set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;firmware.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(lucien_esp32_connect)

# The codec component adds a redundant, unquoted -L argument that breaks paths
# containing spaces. Its prebuilt libraries are already linked by full path.
idf_component_get_property(audio_codec_lib espressif__esp_audio_codec COMPONENT_LIB)
get_target_property(audio_codec_links ${audio_codec_lib} LINK_LIBRARIES)
list(FILTER audio_codec_links EXCLUDE REGEX "^-L ")
set_property(TARGET ${audio_codec_lib} PROPERTY LINK_LIBRARIES "${audio_codec_links}")
get_target_property(audio_codec_interface_links ${audio_codec_lib} INTERFACE_LINK_LIBRARIES)
list(FILTER audio_codec_interface_links EXCLUDE REGEX "^-L |^\\$<LINK_ONLY:-L ")
set_property(TARGET ${audio_codec_lib} PROPERTY INTERFACE_LINK_LIBRARIES "${audio_codec_interface_links}")
