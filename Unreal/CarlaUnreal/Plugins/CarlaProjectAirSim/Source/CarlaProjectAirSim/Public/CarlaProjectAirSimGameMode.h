// Copyright (c) 2026.

#pragma once

#include "Carla/Game/CarlaGameModeBase.h"

#include "CarlaProjectAirSimGameMode.generated.h"

class FSafeProjectAirSimLoader;

/**
 * CARLA remains the authoritative owner of the Unreal world, episode, and
 * traffic lifecycle. Project AirSim is hosted through its exported loader in
 * that same UWorld; its own AProjectAirSimGameMode is deliberately not used.
 */
UCLASS(Config=Game, defaultconfig)
class CARLAPROJECTAIRSIM_API ACarlaProjectAirSimGameMode final
    : public ACarlaGameModeBase
{
  GENERATED_BODY()

 public:
  explicit ACarlaProjectAirSimGameMode(
      const FObjectInitializer& ObjectInitializer);

  virtual ~ACarlaProjectAirSimGameMode() override;

  void InitGame(const FString& MapName, const FString& Options,
                FString& ErrorMessage) override;

  void StartPlay() override;

  void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

 private:
  /// Restores CARLA's project-configured factories before its episode starts.
  void ApplyCarlaBlueprintDefaults();

  /** Disable with -NoProjectAirSim or in DefaultGame.ini for CARLA-only runs. */
  UPROPERTY(Config, EditAnywhere, Category="Project AirSim")
  bool bStartProjectAirSim = true;

  TUniquePtr<FSafeProjectAirSimLoader> ProjectAirSimLoader;
  bool bProjectAirSimStarted = false;
  bool bCarlaBlueprintDefaultsApplied = false;
};
