#pragma once

#include <string>

namespace swbf2vr::hooks {

bool install_sky_hook();
void remove_sky_hook();
void set_sky_projective_fix_active(bool active);
std::string format_sky_status();

}  // namespace swbf2vr::hooks
