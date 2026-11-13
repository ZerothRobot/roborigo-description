$ErrorActionPreference='Stop'
$lib='D:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\api\redist\SolidWorks.Interop.sldworks.dll'
Add-Type -Path $lib
Add-Type -ReferencedAssemblies $lib -TypeDefinition @'
using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
public static class InertialAudit {
 static ISldWorks sw; static IModelDoc2 d; static bool own; static bool opened;
 static Dictionary<string,IComponent2> comps=new Dictionary<string,IComponent2>();
 public static object Open(string path){
  try{sw=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");}catch(COMException){sw=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));own=true;}
  Console.WriteLine("CAD connected; opening source read-only");
  d=(IModelDoc2)sw.GetOpenDocumentByName(path);
  int error=0,warning=0;
  if(d==null){var spec=(IDocumentSpecification)sw.GetOpenDocSpec(path);spec.ReadOnly=true;spec.Silent=true;spec.UseLightWeightDefault=false;spec.LightWeight=false;spec.UseSpeedPak=false;d=(IModelDoc2)sw.OpenDoc7(spec);error=spec.Error;warning=spec.Warning;opened=true;}
  if(d==null)throw new Exception("OpenDoc7 failed: "+error+" warnings="+warning);
  foreach(IComponent2 c in (object[])((IAssemblyDoc)d).GetComponents(true))comps.Add(c.Name2,c);
  return new{Path=d.GetPathName(),ReadOnly=d.IsOpenedReadOnly(),OwnProcess=own,OpenedByAudit=opened,Error=error,Warning=warning,Config=d.ConfigurationManager.ActiveConfiguration.Name,Unsaved=d.GetSaveFlag(),ComponentCount=comps.Count};
 }
 static object Props(IMassProperty2 mp){
  if(mp==null)throw new Exception("null mass property");
  mp.UseSystemUnits=true;mp.IncludeHiddenBodiesOrComponents=true;
  bool ok=mp.Recalculate();
  var opt=(IMassPropertyOverrideOptions)mp.GetOverrideOptions();
  return new{MassKg=mp.Mass,VolumeM3=mp.Volume,COM=(double[])mp.CenterOfMass,Inertia=(double[])mp.GetMomentOfInertia(0),Recalculated=ok,OverrideMass=opt.OverrideMass,OverrideCOM=opt.OverrideCenterOfMass,OverrideInertia=opt.OverrideMomentsOfInertia};
 }
 public static object Inventory(){
  var output=new List<object>();
  foreach(var kv in comps){var c=kv.Value;IModelDoc2 p=(IModelDoc2)c.GetModelDoc2();object props=null;string error=null;string mat=null,db=null;int bodies=-1;string cfg=null;
   if(!c.IsSuppressed()&&p!=null){try{cfg=p.ConfigurationManager.ActiveConfiguration.Name;object info;var bs=(object[])c.GetBodies3(0,out info);bodies=bs==null?0:bs.Length;
    if(p is IPartDoc){if(cfg!=c.ReferencedConfiguration)throw new Exception("Part config differs from instance config");p.ClearSelection2(true);props=Props((IMassProperty2)p.Extension.CreateMassProperty2());mat=((IPartDoc)p).GetMaterialPropertyName2(cfg,out db);}
   }catch(Exception ex){error=ex.Message;}}
   output.Add(new{Name=c.Name2,Path=c.GetPathName(),Suppressed=c.IsSuppressed(),Hidden=c.IsHidden(false),Resolved=p!=null,Config=cfg,ReferencedConfiguration=c.ReferencedConfiguration,SolidBodies=bodies,Material=mat,Properties=props,Error=error});
  } return output;
 }
 public static object Link(string link,string coord,string[] names){
  d.ClearSelection2(true);var selected=new List<object>();var bodies=new List<object>();
  foreach(string n in names){if(!comps.ContainsKey(n))throw new Exception("Missing component "+n);var c=comps[n];if(c.IsSuppressed())throw new Exception("Suppressed selected component "+n);selected.Add(c);object info;var bs=(object[])c.GetBodies3(0,out info);if(bs!=null)bodies.AddRange(bs);}
  var tr=(IMathTransform)d.Extension.GetCoordinateSystemTransformByName(coord);if(tr==null)throw new Exception("Missing coordinate system "+coord);
  var mp=(IMassProperty2)d.Extension.CreateMassProperty2();mp.SelectedItems=selected.ToArray();bool coordOk=mp.SetCoordinateSystem(tr);object result=Props(mp);
  // Independent legacy body-based path, as used by the SW URDF exporter.
  var legacy=(IMassProperty)d.Extension.CreateMassProperty();legacy.UseSystemUnits=true;legacy.SetCoordinateSystem((MathTransform)tr);bool bodiesOk=legacy.AddBodies(bodies.ToArray());
  return new{Link=link,Coordinate=coord,CoordinatesSet=coordOk,ComponentCount=selected.Count,BodyCount=bodies.Count,ComponentProperties=result,LegacyBodiesAdded=bodiesOk,LegacyMassKg=legacy.Mass,LegacyCOM=(double[])legacy.CenterOfMass,LegacyInertia=(double[])legacy.GetMomentOfInertia(0),CoordinateTransform=(double[])tr.ArrayData};
 }
 public static object Whole(){d.ClearSelection2(true);return Props((IMassProperty2)d.Extension.CreateMassProperty2());}
 public static object SelectedGroup(string name,string[] names){
  d.ClearSelection2(true);int count=0;
  foreach(string n in names){if(!comps[n].Select4(true,null,false))throw new Exception("Select4 failed: "+n);count++;}
  var sel=(ISelectionMgr)d.SelectionManager;int actual=sel.GetSelectedObjectCount2(-1);
  if(actual!=count)throw new Exception("selection count "+actual+" expected "+count);
  Console.WriteLine("Selected "+name+" components="+actual);
  var mp=(IMassProperty2)d.Extension.CreateMassProperty2();
  var props=Props(mp);
  d.ClearSelection2(true);
  return new{Link=name,SelectedCount=actual,Properties=props};
 }
 public static IModelDoc2 Document(){return d;} public static ISldWorks Application(){return sw;}
 public static void Close(){if(opened&&d!=null)sw.CloseDoc(d.GetTitle());if(own&&sw!=null)sw.ExitApp();}
}
'@
Add-Type -ReferencedAssemblies $lib -TypeDefinition @'
using System;
using System.IO;
using System.Text;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
public static class CadMeshExport {
 static ISldWorks sw;
 static IModelDoc2 doc;
 static IMathUtility mu;
 static Dictionary<string,IComponent2> comps=new Dictionary<string,IComponent2>();
 static Dictionary<string,float[]> cache=new Dictionary<string,float[]>();
 public static void Init(object app,object intended){sw=(ISldWorks)app;mu=(IMathUtility)sw.GetMathUtility();doc=(IModelDoc2)intended;
  if(!doc.GetPathName().EndsWith("edu3_nqj07.SLDASM",StringComparison.OrdinalIgnoreCase))throw new Exception("Wrong active assembly");
  foreach(IComponent2 c in (object[])((IAssemblyDoc)doc).GetComponents(true))comps.Add(c.Name2,c);
 }
 static double[] Pt(double x,double y,double z,double[]t){return new[]{t[12]*(x*t[0]+y*t[3]+z*t[6])+t[9],t[12]*(x*t[1]+y*t[4]+z*t[7])+t[10],t[12]*(x*t[2]+y*t[5]+z*t[8])+t[11]};}
 public static object Write(string name,string cs,string[] names,string output){
  var coords=doc.Extension.GetCoordinateSystemTransformByName(cs);if(coords==null)throw new Exception("Missing coordinate "+cs);
  var all=new List<double[]>();var audit=new List<object>();
  foreach(string cn in names){
   IComponent2 c;if(!comps.TryGetValue(cn,out c))throw new Exception("Missing component "+cn);
   if(c.IsSuppressed())throw new Exception("Suppressed component "+cn);
   IModelDoc2 pd=(IModelDoc2)c.GetModelDoc2();if(pd==null || !(pd is IPartDoc))throw new Exception("Not resolved part "+cn);
   if(c.ReferencedConfiguration!=pd.ConfigurationManager.ActiveConfiguration.Name)throw new Exception("Inactive configuration "+cn);
   string key=pd.GetPathName()+"|"+c.ReferencedConfiguration;float[]tri;
   if(!cache.TryGetValue(key,out tri)){tri=(float[])((IPartDoc)pd).GetTessTriangles(true);if(tri==null||tri.Length==0||tri.Length%9!=0)throw new Exception("Missing triangles "+cn);cache[key]=tri;}
   IMathTransform tr=(IMathTransform)c.Transform2.Multiply(coords.Inverse());double[]t=(double[])tr.ArrayData;
   var control=(IMathPoint)((IMathPoint)mu.CreatePoint(new[]{(double)tri[0],(double)tri[1],(double)tri[2]})).MultiplyTransform(tr);
   var refp=(double[])control.ArrayData;var calc=Pt(tri[0],tri[1],tri[2],t);for(int k=0;k<3;k++)if(Math.Abs(refp[k]-calc[k])>1e-9)throw new Exception("Transform mismatch");
   for(int i=0;i<tri.Length;i+=3)all.Add(Pt(tri[i],tri[i+1],tri[i+2],t));
   audit.Add(new{Name=cn,Triangles=tri.Length/9,Transform=t});
  }
  var min=new[]{double.PositiveInfinity,double.PositiveInfinity,double.PositiveInfinity};var max=new[]{double.NegativeInfinity,double.NegativeInfinity,double.NegativeInfinity};
  using(var bw=new BinaryWriter(File.Create(output))){
   byte[]head=new byte[80];Encoding.ASCII.GetBytes("CAD tessellation in link frame; SI meters; "+name).CopyTo(head,0);bw.Write(head);bw.Write((uint)(all.Count/3));
   for(int i=0;i<all.Count;i+=3){var a=all[i];var b=all[i+1];var c=all[i+2];double ux=b[0]-a[0],uy=b[1]-a[1],uz=b[2]-a[2],vx=c[0]-a[0],vy=c[1]-a[1],vz=c[2]-a[2];double nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;double len=Math.Sqrt(nx*nx+ny*ny+nz*nz);if(len>0){nx/=len;ny/=len;nz/=len;}bw.Write((float)nx);bw.Write((float)ny);bw.Write((float)nz);
    for(int j=0;j<3;j++)for(int k=0;k<3;k++){double v=all[i+j][k];if(double.IsNaN(v)||double.IsInfinity(v))throw new Exception("Nonfinite vertex");min[k]=Math.Min(min[k],v);max[k]=Math.Max(max[k],v);bw.Write((float)v);}bw.Write((ushort)0);
   }
  }
  return new{Name=name,CoordinateSystem=cs,Triangles=all.Count/3,BoundsMin=min,BoundsMax=max,Components=audit};
 }
 public static bool Dirty(){return doc.GetSaveFlag();}
}
'@
$root='D:\nqj\设置指南编辑器嵌入式教程\docs\robot\乐享\Zero1-edu02'
$src=Join-Path $root 'edu3_nqj07.SLDASM'
$pkg=Join-Path $root 'output\roborigo'
$expectedHash='6ABD1683C41E5485C4F07310FD6400283156F4384B0DCEBF986B927A45A55F3B'
$before=(Get-FileHash -LiteralPath $src -Algorithm SHA256).Hash
if($before -ne $expectedHash){throw 'Source assembly changed since audit; recheck required'}
if((Get-ChildItem -LiteralPath (Join-Path $pkg 'meshes') -File -ErrorAction SilentlyContinue).Count -gt 0){throw 'Mesh output exists; do not overwrite'}
New-Item -ItemType Directory -Path (Join-Path $pkg 'meshes'),(Join-Path $pkg 'urdf'),(Join-Path $pkg 'evidence') -Force|Out-Null
$rows=@(Import-Csv -LiteralPath (Join-Path $root 'output\edu3_nqj19\edu3_nqj07.SLDASM\urdf\edu3_nqj07.SLDASM.csv') -Encoding UTF8)
($rows|Where-Object {$_.'Link Name' -eq 'link_4'}).'SW Components' += ';万向节卡扣^edu3_nqj07-4;万向节卡扣^edu3_nqj07-5'
$result=[ordered]@{SHA256Before=$before;Open=$null;Groups=@();Meshes=@();Whole=$null;Errors=@();SHA256After=$null}
try{
 $result.Open=[InertialAudit]::Open($src)
 $result.Open|ConvertTo-Json -Compress
 [CadMeshExport]::Init([InertialAudit]::Application(),[InertialAudit]::Document())
 foreach($r in $rows){
  $names=[string[]]($r.'SW Components' -split ';')
  $v=[InertialAudit]::SelectedGroup($r.'Link Name',$names)
  $result.Groups+=,$v
  $mesh=[CadMeshExport]::Write($r.'Link Name',$r.'Coordinate System',$names,(Join-Path $pkg ('meshes\'+$r.'Link Name'+'.STL')))
  $result.Meshes+=,$mesh
  Write-Output ('Recomputed and exported '+$r.'Link Name'+' mass='+$v.Properties.MassKg+' triangles='+$mesh.Triangles)
  $result|ConvertTo-Json -Depth 15|Set-Content -LiteralPath (Join-Path $pkg 'evidence\sw_corrected_groups.json') -Encoding utf8
 }
 $result.Whole=[InertialAudit]::Whole()
 $rows|ConvertTo-Json -Depth 5|Set-Content -LiteralPath (Join-Path $pkg 'evidence\source_csv_corrected_groups.json') -Encoding utf8
}catch{ $result.Errors+=,$_.Exception.Message;throw }
finally{
 [InertialAudit]::Close()
 $result.SHA256After=(Get-FileHash -LiteralPath $src -Algorithm SHA256).Hash
 $result|ConvertTo-Json -Depth 15|Set-Content -LiteralPath (Join-Path $pkg 'evidence\sw_corrected_groups.json') -Encoding utf8
}
Write-Output ('CAD export complete: '+$pkg)