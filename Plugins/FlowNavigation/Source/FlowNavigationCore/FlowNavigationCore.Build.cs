using System;
using System.IO;
using System.Collections.Generic;
using System.Security.Cryptography;
using EpicGames.Core;
using UnrealBuildTool;

public class FlowNavigationCore : ModuleRules
{
    private static string Hash(string PathName)
    {
        using (SHA256 Algorithm = SHA256.Create())
        using (FileStream Stream = File.OpenRead(PathName))
            return Convert.ToHexString(Algorithm.ComputeHash(Stream)).ToLowerInvariant();
    }

    public FlowNavigationCore(ReadOnlyTargetRules Target) : base(Target)
    {
        Type = ModuleType.External;
        if (Target.Platform != UnrealTargetPlatform.Linux || Target.Architecture != UnrealArch.X64)
            throw new BuildException("Flow Navigation supports UE5.8.3 Linux x64 only.");
        if (Target.Version.MajorVersion != 5 || Target.Version.MinorVersion != 8 || Target.Version.PatchVersion != 3)
            throw new BuildException("Flow Navigation core requires the verified UE5.8.3 toolchain.");
        string RootOverride = Environment.GetEnvironmentVariable("FLOW_NAVIGATION_CORE_ROOT");
        string ProjectRoot = Target.ProjectFile?.Directory.FullName;
        string CoreRoot = !String.IsNullOrEmpty(RootOverride) ? Path.GetFullPath(RootOverride)
            : ProjectRoot == null ? null : Path.GetFullPath(Path.Combine(ProjectRoot, "../flow-navigation"));
        if (String.IsNullOrEmpty(RootOverride) && (CoreRoot == null
            || !File.Exists(Path.Combine(CoreRoot, "CMakeLists.txt"))))
        {
            UsePackagedCore();
            return;
        }
        if (ProjectRoot == null)
            throw new BuildException("A source build of Flow Navigation requires a project target.");
        string Output = Path.Combine(ProjectRoot, "Intermediate/FlowNavigationCore/ue583-linux-x64");
        string ManifestPath = Path.Combine(Output, "build_manifest.json");
        string Archive = Path.Combine(Output, "libflow_navigation.a");
        string Helper = Path.GetFullPath(Path.Combine(ModuleDirectory, "../../Tools/build_core.py"));
        string Consumer = Path.Combine(Path.GetDirectoryName(Helper), "consumer.cpp");
        string Rebuild = "python3 Plugins/FlowNavigation/Tools/build_core.py --run --replace --core-root \"" + CoreRoot + "\"";
        if (!File.Exists(ManifestPath) || !File.Exists(Archive))
            throw new BuildException("Build the current portable core first from the project directory: " + Rebuild);

        {
            JsonObject Manifest = JsonObject.Read(new FileReference(ManifestPath));
            if (Manifest.GetStringField("schema") != "unrealflow-core-build-v1"
                || !Manifest.GetBoolField("complete")
                || !Manifest.GetBoolField("source_unchanged")
                || Path.GetFullPath(Manifest.GetStringField("core_root")) != CoreRoot)
                throw new BuildException("Flow Navigation core manifest is incomplete or uses another source root. " + Rebuild);
            JsonObject EngineVersion = Manifest.GetObjectField("engine_version");
            if (EngineVersion.GetIntegerField("MajorVersion") != 5
                || EngineVersion.GetIntegerField("MinorVersion") != 8
                || EngineVersion.GetIntegerField("PatchVersion") != 3)
                throw new BuildException("Flow Navigation core was not built for UE5.8.3.");
            if (Hash(Archive) != Manifest.GetObjectField("archive").GetStringField("sha256"))
                throw new BuildException("Flow Navigation archive no longer matches its build manifest. " + Rebuild);
            if (Hash(Helper) != Manifest.GetStringField("helper_sha256")
                || Hash(Consumer) != Manifest.GetObjectField("consumer").GetStringField("source_sha256"))
                throw new BuildException("Flow Navigation build/consumer inputs changed since the core build. " + Rebuild);
            if (Hash(Path.Combine(Output, "unreal-linux-x64.cmake")) != Manifest.GetStringField("toolchain_sha256")
                || Hash(Path.Combine(Output, "compile_commands.json")) != Manifest.GetStringField("compile_commands_sha256"))
                throw new BuildException("Flow Navigation generated toolchain/commands changed since the core build. " + Rebuild);
            JsonObject Tools = Manifest.GetObjectField("tool_sha256");
            foreach (string Tool in Tools.KeyNames)
            {
                if (!File.Exists(Tool) || Hash(Tool) != Tools.GetStringField(Tool))
                    throw new BuildException("Flow Navigation build tool changed: " + Tool + ". " + Rebuild);
                ExternalDependencies.Add(Tool);
            }

            HashSet<string> RecordedInputs = new HashSet<string>(StringComparer.Ordinal);
            JsonObject Sources = Manifest.GetObjectField("source_sha256");
            foreach (string Source in Sources.KeyNames)
            {
                string FullPath = Path.GetFullPath(Path.Combine(CoreRoot, Source));
                if (!FullPath.StartsWith(CoreRoot + Path.DirectorySeparatorChar, StringComparison.Ordinal)
                    || !File.Exists(FullPath) || Hash(FullPath) != Sources.GetStringField(Source))
                    throw new BuildException("Flow Navigation source changed since the core build: " + Source + ". " + Rebuild);
                RecordedInputs.Add(Source);
                ExternalDependencies.Add(FullPath);
            }
            // Additions matter too: do not accept a manifest that silently predates new inputs.
            foreach (string Folder in new[] { "src", "include", "cmake" })
                foreach (string Input in Directory.GetFiles(Path.Combine(CoreRoot, Folder), "*", SearchOption.AllDirectories))
                    if (!RecordedInputs.Contains(Path.GetRelativePath(CoreRoot, Input).Replace('\\', '/')))
                        throw new BuildException("Flow Navigation core manifest omits a current input: " + Input + ". " + Rebuild);
            foreach (string Source in Manifest.GetStringArrayField("target_sources"))
                if (!RecordedInputs.Contains(Source))
                    throw new BuildException("Flow Navigation compiled input is absent from its source manifest.");
        }

        PublicSystemIncludePaths.Add(Path.Combine(CoreRoot, "include"));
        PublicAdditionalLibraries.Add(Archive);
        ExternalDependencies.Add(Archive);
        ExternalDependencies.Add(ManifestPath);
        ExternalDependencies.Add(Helper);
        ExternalDependencies.Add(Consumer);
        ExternalDependencies.Add(Path.Combine(Output, "unreal-linux-x64.cmake"));
        ExternalDependencies.Add(Path.Combine(Output, "compile_commands.json"));
    }
    // BuildPlugin creates its own host project. A consumer of the published
    // SDK needs only the target ABI and the files accompanying this module.
    private void UsePackagedCore()
    {
        string Root = Path.GetFullPath(Path.Combine(ModuleDirectory, "../ThirdParty/FlowNavigationCore/ue583-linux-x64"));
        string Receipt = Path.Combine(Root, "sdk.json");
        if (!File.Exists(Receipt))
            throw new BuildException("Missing packaged Flow Navigation core SDK. Reinstall the complete Linux x64 plugin.");
        JsonObject Sdk = JsonObject.Read(new FileReference(Receipt));
        if (Sdk.GetStringField("abi") != "ue5.8.3-linux-x86_64-clang20-libc++-c++20-v1")
            throw new BuildException("Unsupported Flow Navigation core SDK ABI.");
        JsonObject Files = Sdk.GetObjectField("files");
        var Expected = new HashSet<string>(Files.KeyNames, StringComparer.Ordinal);
        string Include = Path.Combine(Root, "include");
        string Archive = Path.Combine(Root, "libflow_navigation.a");
        if (!Expected.Contains("libflow_navigation.a") || !Expected.Contains("include/flow_navigation/isotropic_field.hpp")
            || !Directory.Exists(Include))
            throw new BuildException("Incomplete Flow Navigation core SDK.");
        foreach (string Name in Expected)
        {
            string FileName = Path.GetFullPath(Path.Combine(Root, Name));
            if (!FileName.StartsWith(Root + Path.DirectorySeparatorChar, StringComparison.Ordinal)
                || !File.Exists(FileName) || Hash(FileName) != Files.GetStringField(Name))
                throw new BuildException("Flow Navigation core SDK file missing or changed: " + Name);
            ExternalDependencies.Add(FileName);
        }
        foreach (string Header in Directory.GetFiles(Include, "*", SearchOption.AllDirectories))
            if (!Expected.Contains(Path.GetRelativePath(Root, Header).Replace('\\', '/')))
                throw new BuildException("Unrecorded Flow Navigation SDK include: " + Header);
        PublicSystemIncludePaths.Add(Include);
        PublicAdditionalLibraries.Add(Archive);
        ExternalDependencies.Add(Receipt);
    }

}
