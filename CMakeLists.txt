if(CONFIG_PYURON_RUNTIME_LAYER_LED)
    target_sources(app PRIVATE src/layer_led_runtime.c)
endif()

if(CONFIG_PYURON_BATTERY_STUDIO_RPC)
    target_sources(app PRIVATE src/battery_studio_rpc.c)
endif()
