# REQUIRES must be registered unconditionally: the build system extracts
# component requirements in an early scripting-mode pass where CONFIG_*
# variables are not available yet. Only SRCS may depend on the config,
# because sources are consumed in the later full registration pass.
set(recording_srcs)
if(CONFIG_VOICE_STICK_OFFLINE_RECORDING)
    set(recording_srcs "recording_store.c" "offline_recorder.c")
endif()

idf_component_register(
    SRCS ${recording_srcs}
    INCLUDE_DIRS "include"
    REQUIRES board fatfs wear_levelling nvs_flash esp_timer
)
