message("=========Checking Apps=========")

if(WIN32)
	add_executable(EvoEngineRuntime WIN32 src/EvoEngineRuntime.cpp resources/EvoEngineRuntime.rc
		resources/EvoEngineRuntime.manifest)
	target_include_directories(EvoEngineRuntime PRIVATE ${EVOENGINE_INCLUDES} "${CMAKE_CURRENT_SOURCE_DIR}/resources")
	target_compile_definitions(EvoEngineRuntime PRIVATE ${EVOENGINE_DEFS})
	target_precompile_headers(EvoEngineRuntime PRIVATE ${EVOENGINE_RUNTIME_PCHS})
	target_link_libraries(EvoEngineRuntime PRIVATE EvoEngine_SDK ${EvoEngine_Services})
	target_link_options(EvoEngineRuntime PRIVATE /ENTRY:mainCRTStartup)
	evoengine_copy_resources(EvoEngineRuntime "$<TARGET_FILE_DIR:EvoEngineRuntime>")
	install(TARGETS EvoEngineRuntime RUNTIME DESTINATION "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
	evoengine_install_target_pdb(EvoEngineRuntime "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
	evoengine_install_runtime_payload("${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
endif()

if(NOT EVOENGINE_WITH_EDITOR)
	return()
endif()

add_custom_target(AppResourceCopy)
get_property(editor_packages GLOBAL PROPERTY EVOENGINE_EDITOR_PACKAGE_TARGETS)
add_dependencies(AppResourceCopy EvoEngine_EditorSDK ${editor_packages})

set(EVOENGINE_APP_BUILD_RUNTIME_DIR ${CMAKE_CURRENT_BINARY_DIR})
if(CMAKE_CONFIGURATION_TYPES)
	set(EVOENGINE_APP_BUILD_RUNTIME_DIR ${CMAKE_CURRENT_BINARY_DIR}/$<CONFIG>)
endif()
set(EVOENGINE_APP_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src)
set(EVOENGINE_APP_RESOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/resources)
set(EVOENGINE_APP_DEMO_PREVIEW_DIR ${CMAKE_SOURCE_DIR}/Resources/Launcher/DemoPreviews)

if(WIN32)
	add_executable(EvoEngineRuntimeExporter
		${EVOENGINE_APP_SOURCE_DIR}/EvoEngineRuntimeExporter.cpp
		${EVOENGINE_APP_RESOURCE_DIR}/EvoEngineRuntime.rc
		${EVOENGINE_APP_RESOURCE_DIR}/EvoEngineRuntime.manifest
		)
	target_include_directories(EvoEngineRuntimeExporter PRIVATE "${EVOENGINE_APP_RESOURCE_DIR}")
	target_compile_features(EvoEngineRuntimeExporter PRIVATE cxx_std_17)
	target_compile_definitions(EvoEngineRuntimeExporter PRIVATE NOMINMAX UNICODE _UNICODE)
	target_compile_options(EvoEngineRuntimeExporter PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8;/W4>)
	target_link_libraries(EvoEngineRuntimeExporter PRIVATE nlohmann_json bcrypt)
	install(TARGETS EvoEngineRuntimeExporter RUNTIME DESTINATION "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
	evoengine_install_target_pdb(EvoEngineRuntimeExporter "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
	set_property(TARGET EvoEngineRuntimeExporter PROPERTY FOLDER Executables)
endif()

evoengine_copy_resources(AppResourceCopy ${EVOENGINE_APP_BUILD_RUNTIME_DIR})
evoengine_clear_shader_binaries(AppResourceCopy ${EVOENGINE_APP_BUILD_RUNTIME_DIR})
evoengine_copy_resources(AppResourceCopy ${EVOENGINE_APP_INSTALL_RUNTIME_DIR})
evoengine_clear_shader_binaries(AppResourceCopy ${EVOENGINE_APP_INSTALL_RUNTIME_DIR})
add_custom_command(TARGET AppResourceCopy POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E make_directory ${EVOENGINE_APP_BUILD_RUNTIME_DIR}/Launcher/DemoPreviews
			COMMAND ${CMAKE_COMMAND} -E copy_directory
			${EVOENGINE_APP_DEMO_PREVIEW_DIR} ${EVOENGINE_APP_BUILD_RUNTIME_DIR}/Launcher/DemoPreviews VERBATIM)
add_custom_command(TARGET AppResourceCopy POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E make_directory ${EVOENGINE_APP_INSTALL_RUNTIME_DIR}/Launcher/DemoPreviews
			COMMAND ${CMAKE_COMMAND} -E copy_directory
			${EVOENGINE_APP_DEMO_PREVIEW_DIR} ${EVOENGINE_APP_INSTALL_RUNTIME_DIR}/Launcher/DemoPreviews VERBATIM)
add_custom_command(TARGET AppResourceCopy POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E copy
			${EVOENGINE_APP_RESOURCE_DIR}/imgui.ini ${EVOENGINE_APP_BUILD_RUNTIME_DIR} VERBATIM)
add_custom_command(TARGET AppResourceCopy POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E copy
			${EVOENGINE_APP_RESOURCE_DIR}/imgui.ini ${EVOENGINE_APP_INSTALL_RUNTIME_DIR} VERBATIM)

set_property(TARGET AppResourceCopy PROPERTY FOLDER PostBuildActions)

add_library(EvoEngine_DemoScene STATIC
	${CMAKE_CURRENT_SOURCE_DIR}/include/DemoScene.hpp
	${EVOENGINE_APP_SOURCE_DIR}/DemoScene.cpp
	)
target_compile_definitions(EvoEngine_DemoScene
	PRIVATE
	${DEFAULT_PROJECT_DEF}
	${EVOENGINE_DEFS}
	)
target_include_directories(EvoEngine_DemoScene
	PUBLIC
	${CMAKE_CURRENT_SOURCE_DIR}/include
	${EVOENGINE_INCLUDES}
	)
target_precompile_headers(EvoEngine_DemoScene
	PRIVATE
	${EVOENGINE_PCHS}
	)
target_link_libraries(EvoEngine_DemoScene
	PUBLIC
	EvoEngine_EditorSDK
	${EvoEngine_Services}
	)
if (EVOENGINE_ENABLE_RUNTIME_PACKAGES AND EvoEngine_RuntimePackages)
	add_dependencies(EvoEngine_DemoScene ${EvoEngine_RuntimePackages})
endif()
if (CMAKE_CXX_COMPILER_ID STREQUAL GNU)
	target_compile_options(EvoEngine_DemoScene PRIVATE -Werror)
elseif (MSVC)
	target_compile_options(EvoEngine_DemoScene PRIVATE /EHsc /W2 /FS /c)
elseif (CMAKE_CXX_COMPILER_ID STREQUAL Clang)
	target_compile_options(EvoEngine_DemoScene PRIVATE -fPIC --no-warnings -Wno-c++98-compat -Wno-c++98-compat-pedantic -Wno-newline-eof -Wno-padded -Wno-exit-time-destructors -Wno-global-constructors -Wno-constant-conversion)
endif ()
set_property(TARGET EvoEngine_DemoScene PROPERTY FOLDER Libraries)

function(register_evoengine_app app_name default_enable)
	if (${CMAKE_BINARY_DIR} STREQUAL ${PROJECT_BINARY_DIR})
		set(option_name EvoEngine_App-${app_name})
		option(${option_name} "Build ${app_name} application" ${default_enable})
		if(${option_name})
			if (WIN32)
				add_executable(${app_name}
					${EVOENGINE_APP_SOURCE_DIR}/${app_name}.cpp
					${EVOENGINE_APP_RESOURCE_DIR}/${app_name}.rc
					)
				set_target_properties(${app_name} PROPERTIES WIN32_EXECUTABLE TRUE)
			else()
				add_executable(${app_name}
					${EVOENGINE_APP_SOURCE_DIR}/${app_name}.cpp
					)
			endif()
			if (${app_name} STREQUAL "EvoEngineLauncher")
				target_sources(${app_name}
					PRIVATE
					${EVOENGINE_APP_SOURCE_DIR}/LauncherUtils.cpp
					${CMAKE_CURRENT_SOURCE_DIR}/include/DemoProfiles.hpp
					${EVOENGINE_APP_SOURCE_DIR}/DemoProfiles.cpp
					)
			endif()
			if (${app_name} STREQUAL "EvoEngineEditor" OR ${app_name} STREQUAL "DemoApp" OR ${app_name} STREQUAL "DDGIApp")
				target_sources(${app_name}
					PRIVATE
					${CMAKE_CURRENT_SOURCE_DIR}/include/DemoProfiles.hpp
					${EVOENGINE_APP_SOURCE_DIR}/DemoProfiles.cpp
					)
			endif()
			if (${app_name} STREQUAL "EvoEngineEditor")
				target_sources(${app_name}
					PRIVATE
					${CMAKE_CURRENT_SOURCE_DIR}/include/DemoAuthoringCommandLine.hpp
					${EVOENGINE_APP_SOURCE_DIR}/DemoAuthoringCommandLine.cpp
					)
			endif()
			target_compile_definitions(${app_name}
				PRIVATE
				${DEFAULT_PROJECT_DEF}
				${EVOENGINE_DEFS}
				EVOENGINE_BUILD_CONFIGURATION="$<CONFIG>"
				)
			target_include_directories(${app_name}
				PRIVATE
				${EVOENGINE_INCLUDES}
				${CMAKE_CURRENT_SOURCE_DIR}/include
				${EVOENGINE_APP_RESOURCE_DIR}
				)
			target_precompile_headers(${app_name}
				PRIVATE
				${EVOENGINE_PCHS}
				)
			target_link_libraries(${app_name}
				PRIVATE
				EvoEngine_EditorSDK
				${EvoEngine_Services}
				)
			if (${app_name} STREQUAL "EvoEngineEditor" OR ${app_name} STREQUAL "DemoApp" OR ${app_name} STREQUAL "DDGIApp")
				target_link_libraries(${app_name}
					PRIVATE
					EvoEngine_DemoScene
					)
			endif()
			if (EVOENGINE_ENABLE_RUNTIME_PACKAGES AND EvoEngine_RuntimePackages)
				add_dependencies(${app_name} ${EvoEngine_RuntimePackages})
			endif()

			if (CMAKE_CXX_COMPILER_ID STREQUAL GNU)
				target_compile_options(${app_name} PRIVATE -Werror)
			elseif (MSVC)
				target_compile_options(${app_name} PRIVATE /EHsc /W2 /c)
				if (WIN32)
					target_sources(${app_name} PRIVATE ${EVOENGINE_APP_RESOURCE_DIR}/EvoEngineRuntime.manifest)
					target_link_options(${app_name} PRIVATE /ENTRY:mainCRTStartup)
				endif()
			elseif (CMAKE_CXX_COMPILER_ID STREQUAL Clang)
				target_compile_options(${app_name} PRIVATE -fPIC --no-warnings -Wno-c++98-compat -Wno-c++98-compat-pedantic -Wno-newline-eof -Wno-padded -Wno-exit-time-destructors -Wno-global-constructors -Wno-constant-conversion)
			endif ()

			add_dependencies(${app_name} AppResourceCopy)
			evoengine_deploy_target_runtime(${app_name} "${EVOENGINE_APP_INSTALL_RUNTIME_DIR}")
			install(TARGETS ${app_name}
				RUNTIME DESTINATION "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
			evoengine_install_target_pdb(${app_name} "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
			set_property(TARGET ${app_name} PROPERTY FOLDER Executables)
			message("Enabled [${app_name}] application.")
		endif ()
	endif ()
endfunction()

register_evoengine_app(EvoEngineEditor ON)
register_evoengine_app(EvoEngineLauncher ON)
if(TARGET EvoEngineLauncher AND TARGET EvoEngineRuntimeExporter)
	add_dependencies(EvoEngineLauncher EvoEngineRuntimeExporter)
endif()

register_evoengine_app(DemoApp OFF)
register_evoengine_app(DDGIApp OFF)
register_evoengine_app(EcoSysLabApp OFF)
register_evoengine_app(DigitalAgricultureApp OFF)
register_evoengine_app(LSystemApp OFF)
register_evoengine_app(TreeBatchApp ON)
# Console CLI tool: do not use the Windows GUI subsystem. Batch logic lives in EcoSysLabPackage
# (EcoSysLabRunTreeBatch); the host loads Packages/EcoSysLabPackage.dll via PackageManager.
if(TARGET TreeBatchApp)
	if(WIN32)
		set_target_properties(TreeBatchApp PROPERTIES WIN32_EXECUTABLE FALSE)
	endif()
	if(TARGET EcoSysLabPackage)
		add_dependencies(TreeBatchApp EcoSysLabPackage)
	endif()
endif()

# kinDS-only worker EXE (no EvoEngine / Vulkan). Same layout/install path as other apps,
# but intentionally not register_evoengine_app — it must stay a lightweight companion.
function(register_kinds_worker_app app_name default_enable)
	if (NOT ${CMAKE_BINARY_DIR} STREQUAL ${PROJECT_BINARY_DIR})
		return()
	endif()
	set(option_name EvoEngine_App-${app_name})
	option(${option_name} "Build ${app_name} application" ${default_enable})
	if(NOT ${option_name})
		return()
	endif()

	if (WIN32)
		add_executable(${app_name}
			${EVOENGINE_APP_SOURCE_DIR}/${app_name}.cpp
			${EVOENGINE_APP_RESOURCE_DIR}/${app_name}.rc
			)
	else()
		add_executable(${app_name}
			${EVOENGINE_APP_SOURCE_DIR}/${app_name}.cpp
			)
	endif()
	target_compile_features(${app_name} PRIVATE cxx_std_20)
	target_include_directories(${app_name} PRIVATE ${EVOENGINE_APP_RESOURCE_DIR})
	target_link_libraries(${app_name} PRIVATE kinDS)
	if (CMAKE_CXX_COMPILER_ID STREQUAL MSVC)
		target_compile_options(${app_name} PRIVATE /EHsc /W2 /c)
	endif()

	# Install beside EvoEngineEditor so SpawnPrecomputeWorker can find it by exe dir.
	evoengine_deploy_target_runtime(${app_name} "${EVOENGINE_APP_INSTALL_RUNTIME_DIR}")
	install(TARGETS ${app_name} RUNTIME DESTINATION "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
	evoengine_install_target_pdb(${app_name} "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
	set_property(TARGET ${app_name} PROPERTY FOLDER Executables)
	message("Enabled [${app_name}] application (kinDS-only).")
endfunction()

register_kinds_worker_app(KineticMeshPrecomputeApp ON)
if(TARGET EvoEngineEditor AND TARGET KineticMeshPrecomputeApp)
	add_dependencies(EvoEngineEditor KineticMeshPrecomputeApp)
endif()
if(TARGET TreeBatchApp AND TARGET KineticMeshPrecomputeApp)
	add_dependencies(TreeBatchApp KineticMeshPrecomputeApp)
endif()

# Setup an empty application for quicker compilation for testing SDK
if (${CMAKE_BINARY_DIR} STREQUAL ${PROJECT_BINARY_DIR})
	evoengine_install_runtime_payload("${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
	install(FILES ${EVOENGINE_APP_RESOURCE_DIR}/imgui.ini
		DESTINATION "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}")
	install(DIRECTORY ${EVOENGINE_APP_DEMO_PREVIEW_DIR}/
		DESTINATION "${EVOENGINE_INSTALL_APP_RUNTIME_DIR}/Launcher/DemoPreviews"
		OPTIONAL)
endif ()
