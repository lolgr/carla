// Copyright (c) 2026.

using System.IO;
using UnrealBuildTool;

public class CarlaProjectAirSim : ModuleRules
{
    public CarlaProjectAirSim(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDependencyModuleNames.AddRange(new[]
        {
            "Core",
            "CoreUObject",
            "Engine",
            "Carla",
            "ProjectAirSim",
            // CARLA's public GameMode header reaches vehicle headers that
            // include ChaosVehicleWheel.h.
            "ChaosVehicles"
        });

        PrivateDependencyModuleNames.AddRange(new[]
        {
            "Projects"
        });

        // AUnrealSimLoader is exported by ProjectAirSim, but its public header
        // currently includes ProjectAirSim implementation headers. This keeps
        // the workaround isolated to this adapter; neither upstream plugin is
        // modified. Remove it when ProjectAirSim exports a slim loader header.
        string ProjectAirSimRoot = Path.GetFullPath(Path.Combine(
            PluginDirectory, "..", "ProjectAirSim"));
        PrivateIncludePaths.AddRange(new[]
        {
            Path.Combine(ProjectAirSimRoot, "Source", "ProjectAirSim", "Private"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "core_sim", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "simserver", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "physics", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "rendering_scene", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "multirotor_api", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "rover_api", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "mavlinkcom", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "eigen", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "assimp", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "json", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "nng", "include"),
            Path.Combine(ProjectAirSimRoot, "SimLibs", "shared_libs", "onnxruntime", "include")
        });
    }
}
