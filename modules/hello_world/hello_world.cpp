#include "hello_world.hpp"

HelloWorld::HelloWorld(const px4::wq_config_t &config) :
	ScheduledWorkItem(MODULE_NAME, config)
{

}

void HelloWorld::Run()
{
	printf("Hello World !!!\n");
}