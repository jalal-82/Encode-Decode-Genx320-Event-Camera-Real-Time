#pragma once


#include <metavision/sdk/stream/camera.h>

#include <string>
#include <vector>

using Event = Metavision::EventCD;


namespace processing {

   
    bool setup(const std::string& config_name);

    
    void process_batch(const std::vector<Event>& events);

    
    void teardown();


} // namespace processing