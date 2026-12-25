# FreeRTOS and all callers must agree on the task layout.
if(ZC_DIAGNOSTICS)
  sdk_add_compile_definitions(-DZC_DIAGNOSTICS=1)
else()
  sdk_add_compile_definitions(-DZC_DIAGNOSTICS=0)
endif()
if(CONFIG_BACKTRACE)
  # Only the SDK unwinder uses FILE streams. Console floats use SDK vsnprintf.
  sdk_add_link_options(-Wl,--defsym=vfprintf=__i_vfprintf)
endif()

# Source archives can be built without a Git repository.
set(dangofbt_revision archive)
set(dangofbt_branch unknown)
if(EXISTS "${PORT}/../.git")
  execute_process(COMMAND git rev-parse --short=10 HEAD WORKING_DIRECTORY "${PORT}"
                  OUTPUT_VARIABLE dangofbt_revision OUTPUT_STRIP_TRAILING_WHITESPACE)
  execute_process(COMMAND git rev-parse --abbrev-ref HEAD WORKING_DIRECTORY "${PORT}"
                  OUTPUT_VARIABLE dangofbt_branch OUTPUT_STRIP_TRAILING_WHITESPACE)
  string(REGEX REPLACE "[^A-Za-z0-9_./+-]" "_" dangofbt_branch "${dangofbt_branch}")
endif()
set(DANGOFBT_BUILD_INFO
    APP_BUILD_VERSION=${dangofbt_revision}
    FW_GIT_BRANCH="${dangofbt_branch}"
    FW_GIT_REPO_URL="https://github.com/DangoVR/DangoFBT-Tracker-BL702"
    FW_GIT_AUTHOR="DangoVR")
