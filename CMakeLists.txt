if(CONFIG_PYURON_RUNTIME_LAYER_LED)
    target_sources(app PRIVATE src/layer_led_runtime.c)
endif()

if(CONFIG_PYURON_BATTERY_STUDIO_RPC)
    target_sources(app PRIVATE src/battery_studio_rpc.c)
endif()

if(CONFIG_PYURON_TRACKBALL_DEADZONE)
    target_sources(app PRIVATE src/trackball_deadzone.c)
endif()

if(CONFIG_PYURON_BALL_MODE_TOGGLE)
    target_sources(app PRIVATE src/behavior_ball_mode_toggle.c)
endif()

if(CONFIG_PYURON_STUCK_MOD_GUARD)
    target_sources(app PRIVATE src/stuck_mod_guard.c)
endif()

if(CONFIG_PYURON_TRACKBALL_PROFILES)
    target_sources(app PRIVATE src/trackball_profiles.c)
endif()

if(CONFIG_PYURON_TRACKBALL_GESTURE)
    target_sources(app PRIVATE src/trackball_gesture.c)
endif()
