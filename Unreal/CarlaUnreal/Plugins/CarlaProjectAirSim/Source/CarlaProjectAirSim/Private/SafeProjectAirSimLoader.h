// Copyright (c) 2026.

#pragma once

// Project AirSim 5.8 leaves these optional actor pointers uninitialised in
// AUnrealSimLoader. A /Sim/LoadScene request then dereferences random values
// while unloading an empty startup scene. This adapter-only declaration makes
// the existing loader safe without changing the Project AirSim plugin.
#pragma push_macro("private")
#define private public
#include "UnrealSimLoader.h"
#pragma pop_macro("private")

class FSafeProjectAirSimLoader final : public AUnrealSimLoader {
 public:
  explicit FSafeProjectAirSimLoader(const FString& SimLogDir)
      : AUnrealSimLoader(SimLogDir) {
    UnrealWorld = nullptr;
    UnrealScene = nullptr;
    GISRenderer = nullptr;
    UnrealSimTopicData = nullptr;
  }
};
