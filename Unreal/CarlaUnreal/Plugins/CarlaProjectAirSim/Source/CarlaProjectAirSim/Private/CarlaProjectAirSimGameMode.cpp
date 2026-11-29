// Copyright (c) 2026.

#include "CarlaProjectAirSimGameMode.h"
#include "SafeProjectAirSimLoader.h"

#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "Modules/ModuleManager.h"
#include "UObject/UnrealType.h"

DEFINE_LOG_CATEGORY_STATIC(LogCarlaProjectAirSim, Log, All);

namespace {
constexpr TCHAR CarlaBlueprintGameModePath[] =
    TEXT("/Game/Carla/Blueprints/Game/CarlaGameMode.CarlaGameMode_C");

void CopyGameModeProperty(UObject* Destination, const UObject* Source,
                          const FName PropertyName) {
  FProperty* Property =
      FindFProperty<FProperty>(ACarlaGameModeBase::StaticClass(), PropertyName);
  if (Property != nullptr) {
    Property->CopyCompleteValue_InContainer(Destination, Source);
  }
}
}  // namespace

ACarlaProjectAirSimGameMode::ACarlaProjectAirSimGameMode(
    const FObjectInitializer& ObjectInitializer)
    : Super(ObjectInitializer) {
}

ACarlaProjectAirSimGameMode::~ACarlaProjectAirSimGameMode() = default;

void ACarlaProjectAirSimGameMode::InitGame(const FString& MapName,
                                           const FString& Options,
                                           FString& ErrorMessage) {
  ApplyCarlaBlueprintDefaults();
  Super::InitGame(MapName, Options, ErrorMessage);
}

void ACarlaProjectAirSimGameMode::ApplyCarlaBlueprintDefaults() {
  if (bCarlaBlueprintDefaultsApplied) {
    return;
  }
  bCarlaBlueprintDefaultsApplied = true;

  UClass* CarlaBlueprintGameMode =
      LoadClass<ACarlaGameModeBase>(nullptr, CarlaBlueprintGameModePath);
  if (CarlaBlueprintGameMode == nullptr) {
    UE_LOG(LogCarlaProjectAirSim, Error,
           TEXT("Could not load CARLA's Blueprint game mode defaults from %s."),
           CarlaBlueprintGameModePath);
    return;
  }

  const UObject* CarlaBlueprintDefaults =
      CarlaBlueprintGameMode->GetDefaultObject();
  CopyGameModeProperty(this, CarlaBlueprintDefaults, TEXT("ActorFactories"));
  CopyGameModeProperty(this, CarlaBlueprintDefaults, TEXT("WeatherClass"));
  UE_LOG(LogCarlaProjectAirSim, Log,
         TEXT("Copied CARLA actor-factory and weather defaults from CarlaGameMode_C."));
}

void ACarlaProjectAirSimGameMode::StartPlay() {
  // This calls CARLA's normal GameMode startup path. Project AirSim starts
  // afterwards so its robots and sensors are spawned into CARLA's live world.
  Super::StartPlay();

  if (!bStartProjectAirSim ||
      FParse::Param(FCommandLine::Get(), TEXT("NoProjectAirSim"))) {
    UE_LOG(LogCarlaProjectAirSim, Log,
           TEXT("Project AirSim integration disabled; CARLA remains active."));
    return;
  }

  if (GetWorld() == nullptr) {
    UE_LOG(LogCarlaProjectAirSim, Error,
           TEXT("Project AirSim was not started: CARLA GameMode has no world."));
    return;
  }

  // Loading the module before constructing the loader guarantees its plugin
  // resources and shader directory are registered.
  FModuleManager::LoadModuleChecked<IModuleInterface>(TEXT("ProjectAirSim"));

  ProjectAirSimLoader =
      MakeUnique<FSafeProjectAirSimLoader>(FPaths::ProjectLogDir());
  ProjectAirSimLoader->LaunchSimulation(GetWorld());
  bProjectAirSimStarted = true;

  UE_LOG(LogCarlaProjectAirSim, Log,
         TEXT("Project AirSim started in CARLA's UWorld. CARLA remains the "
              "GameMode and episode owner."));
}

void ACarlaProjectAirSimGameMode::EndPlay(
    const EEndPlayReason::Type EndPlayReason) {
  // Teardown must precede CARLA's world teardown because Project AirSim
  // destroys actors and sensor components from this UWorld.
  if (bProjectAirSimStarted && ProjectAirSimLoader.IsValid()) {
    ProjectAirSimLoader->TeardownSimulation();
  }
  ProjectAirSimLoader.Reset();
  bProjectAirSimStarted = false;

  Super::EndPlay(EndPlayReason);
}
