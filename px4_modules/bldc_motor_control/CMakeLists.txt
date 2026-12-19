px4_add_module(
	MODULE modules__bldc_motor_control
	MAIN bldc_motor_control
	STACK_MAIN 2048
	SRCS
		src/pid_controller.cpp
		src/throttle_ramp.cpp
		src/safety_monitor.cpp
		src/bldc_controller.cpp
		src/bldc_motor_control.cpp
	INCLUDES
		${CMAKE_CURRENT_SOURCE_DIR}/include
		${CMAKE_CURRENT_SOURCE_DIR}/src
	DEPENDS
		px4_work_queue
)
