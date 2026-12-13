// Test-only access to the face-tiling engine implementation.
//
// Many legacy kernel tests exercise Model methods and namespace-local helpers
// that are intentionally not part of the public CLI API.  To keep those tests
// without restoring a monolithic main.cpp, they include this single engine
// translation unit and link the shared core/input/solver objects.
#pragma once

#include "../src/face_tiling.cpp"
