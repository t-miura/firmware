#pragma once

#include "configuration.h"

namespace graphics
{
#if HAS_TFT && defined(HAS_QZSS_DCR)
void showMuiScreenForReceivedMessage();
#else
inline void showMuiScreenForReceivedMessage() {}
#endif
} // namespace graphics
