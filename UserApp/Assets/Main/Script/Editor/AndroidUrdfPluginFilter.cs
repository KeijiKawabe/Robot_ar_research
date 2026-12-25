using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;

// URDF Importer marks both Windows Assimp DLLs as compatible with Android.
// Filter the player build without modifying the package cache or Editor imports.
public sealed class AndroidUrdfPluginFilter : IPreprocessBuildWithReport
{
    const string WindowsPlugins =
        "Packages/com.unity.robotics.urdf-importer/Runtime/UnityMeshImporter/Plugins/AssimpNet/Native/win/";

    public int callbackOrder => 0;

    public void OnPreprocessBuild(BuildReport report)
    {
        if (report.summary.platform != BuildTarget.Android) return;

        foreach (var arch in new[] { "x86", "x86_64" })
        {
            var path = WindowsPlugins + arch + "/assimp.dll";
            if (AssetImporter.GetAtPath(path) is PluginImporter plugin)
                plugin.SetIncludeInBuildDelegate(_ => EditorUserBuildSettings.activeBuildTarget != BuildTarget.Android);
        }
    }
}
