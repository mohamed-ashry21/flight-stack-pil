px4_add_module(
	MODULE modules__hello_world
	MAIN hello_world
	STACK_MAIN 2000
	SRCS
		hello_world.cpp
		hello_world_main.cpp
	DEPENDS
)
