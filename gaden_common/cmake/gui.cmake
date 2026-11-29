add_subdirectory(third_party/gaden_gui)
# gaden_gui (submodule) uses std::find without including <algorithm>; older libstdc++
# pulled it in transitively, GCC 15 (Ubuntu 26.04 / Lyrical) does not.
target_compile_options(gaden_gui PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:SHELL:-include algorithm>")
install(
    TARGETS gaden_gui
    DESTINATION lib/${PROJECT_NAME}
)
