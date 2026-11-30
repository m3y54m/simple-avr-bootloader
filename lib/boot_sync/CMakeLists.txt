# Shared RAM flag used by the app to request a firmware update from the bootloader.
# Linking this target also places the .bootflag section at BOOT_FLAG_ADDRESS,
# so the bootloader and the app are guaranteed to agree on the address.
add_library(boot_sync INTERFACE)
target_include_directories(boot_sync INTERFACE include)
target_link_options(boot_sync INTERFACE "-Wl,--section-start=.bootflag=${BOOT_FLAG_ADDRESS}")
