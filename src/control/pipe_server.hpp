#pragma once

#include <functional>
#include <string>

namespace swbf2vr::control {

using PipeCommandHandler = std::function<std::string(const std::string&)>;

bool start_pipe_server(PipeCommandHandler handler);
void stop_pipe_server();

}  // namespace swbf2vr::control
