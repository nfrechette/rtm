project(rtm_unit_tests CXX)

include_directories("${PROJECT_SOURCE_DIR}/../../includes")
include_directories("${PROJECT_SOURCE_DIR}/../../external/catch2/single_include")
include_directories("${PROJECT_SOURCE_DIR}/../sources")

# Grab all of our test source files
file(GLOB_RECURSE ALL_TEST_SOURCE_FILES LIST_DIRECTORIES false
	${PROJECT_SOURCE_DIR}/../sources/*.h
	${PROJECT_SOURCE_DIR}/../sources/*.cpp)

if(NOT WITH_VECTOR_MIX_TESTS)
	# The vector_mix unit tests are slow to compile, do not compile them when they are disabled
	file(GLOB VECTOR_MIX_SOURCE_FILES LIST_DIRECTORIES false
		${PROJECT_SOURCE_DIR}/../sources/vector_mix/*.cpp)
	list(REMOVE_ITEM ALL_TEST_SOURCE_FILES ${VECTOR_MIX_SOURCE_FILES})
endif()

create_source_groups("${ALL_TEST_SOURCE_FILES}" ${PROJECT_SOURCE_DIR}/..)

# Grab all of our main source files
file(GLOB_RECURSE ALL_MAIN_SOURCE_FILES LIST_DIRECTORIES false
	${PROJECT_SOURCE_DIR}/*.cpp)

create_source_groups("${ALL_MAIN_SOURCE_FILES}" ${PROJECT_SOURCE_DIR})

add_executable(${PROJECT_NAME} ${ALL_TEST_SOURCE_FILES} ${ALL_MAIN_SOURCE_FILES})

if(CMAKE_GENERATOR STREQUAL "Xcode")
	# Xcode links with '-no_adhoc_codesign' and signs the executable after the post-build commands.
	# On arm64, the OS stops an executable without a signature, so catch_discover_tests finds no tests.
	# Do not let Xcode sign the executable: the linker then signs it ad hoc, before the post-build commands.
	set_property(TARGET ${PROJECT_NAME} PROPERTY XCODE_ATTRIBUTE_CODE_SIGNING_ALLOWED NO)
endif()

if(NOT IS_CROSS_COMPILING OR CMAKE_CROSSCOMPILING_EMULATOR)
	# Detect the unit tests only when we can run them: natively, or with the emulator of the toolchain
	list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/../../external/catch2/contrib")
	include(CTest)
	include(Catch)
	catch_discover_tests(${PROJECT_NAME})
endif()

setup_default_compiler_flags(${PROJECT_NAME})

if(PLATFORM_ANDROID)
	# On Android, Catch2 writes its debug output with __android_log_write
	target_link_libraries(${PROJECT_NAME} PRIVATE log)
endif()

if(MSVC)
	if(CPU_INSTRUCTION_SET MATCHES "arm64" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
		# Exceptions are not enabled by default for ARM targets and clang-cl, enable them
		target_compile_options(${PROJECT_NAME} PRIVATE /EHsc)
	endif()
endif()

# Throw on failure to allow us to catch them and recover
add_definitions(-DRTM_ON_ASSERT_THROW)

if(WITH_VECTOR_MIX_TESTS)
	# Enable vector_mix unit tests
	add_definitions(-DRTM_IMPL_WITH_VECTOR_MIX_TESTS)
endif()

install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION bin)
