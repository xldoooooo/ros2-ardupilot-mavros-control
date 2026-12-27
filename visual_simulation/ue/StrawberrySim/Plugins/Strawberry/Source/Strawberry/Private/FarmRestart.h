// In a packaged Win64 viewer the DX12 device is selected before the first world.
#pragma once

// Called at PostConfigInit, before committing graphics memory for the new device.
void FarmWaitForRestart();
