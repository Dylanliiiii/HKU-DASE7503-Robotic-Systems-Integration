$ErrorActionPreference = 'Stop'
$cadInterop = 'E:\Apps_Work\SolidWorks 2026\Program Files\SOLIDWORKS Corp\SOLIDWORKS\api\redist\SolidWorks.Interop.sldworks.dll'
Add-Type -Path $cadInterop
$packCode = @'
using System;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
public static class NativeCadPack {
 public static string Run(string path) {
  ISldWorks app = (ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
  IModelDoc2 doc = (IModelDoc2)app.ActiveDoc;
  if (doc == null || !doc.GetPathName().EndsWith("\\car.SLDASM", StringComparison.OrdinalIgnoreCase)) throw new Exception("Activate car first");
  IModelDocExtension ext = doc.Extension;
  PackAndGo pack = ext.GetPackAndGo();
  pack.FlattenToSingleFolder = true;
  pack.IncludeDrawings = false;
  pack.IncludeSimulationResults = false;
  pack.IncludeSuppressed = false;
  if (!pack.SetSaveToName(true, path)) throw new Exception("Set destination failed");
  Array statuses = (Array)ext.SavePackAndGo(pack);
  string result = "";
  foreach (object value in statuses) {
    result += Convert.ToInt32(value).ToString() + ",";
    if (Convert.ToInt32(value) != 0) throw new Exception("Pack save error " + value);
  }
  return result;
 }
}
'@
Add-Type -TypeDefinition $packCode -ReferencedAssemblies $cadInterop
$packDestination = Join-Path $PSScriptRoot 'Car_Lift_Editable_PackAndGo.zip'
[NativeCadPack]::Run($packDestination)
Get-Item -LiteralPath $packDestination | Select-Object Name,Length
