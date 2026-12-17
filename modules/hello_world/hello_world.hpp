/**
 * @file hellow_world.hpp
 * Implementation of function that print "hellow world".
 * * @author UDC GNC Team
 */

#include <memory>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

class HelloWorld final : public px4::ScheduledWorkItem
{
public:
	HelloWorld( const px4::wq_config_t &config );

private:
	void Run() override;
};