#include "hello_world.hpp"

extern "C" __EXPORT int hello_world_main(int argc, char *argv[])
{
	PX4_INFO("!! Hello it is UDC GNC Team  !!");

	static auto hello = std::make_unique<HelloWorld>(px4::wq_configurations::INS0);

	hello->ScheduleOnInterval(5000000); // 0.2hz

	return 0;
}