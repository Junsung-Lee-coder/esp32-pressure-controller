
function Gate($need){
 $g=[ordered]@{at=(Get-Date).ToString('o');reasons=@()}
 $c=@();foreach($l in @(& typeperf '\Processor(_Total)\% Processor Time' -si 1 -sc 5 2>$null)){if([string]$l -match '^"[^"]+","([0-9.]+)"'){$c+=[double]$matches[1]}}
 $g.cpu_src='typeperf'
 if($c.Count -lt 3){$c=@();$g.cpu_src='cim';1..4|%{$c+=[double](Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor -Filter "Name='_Total'").PercentProcessorTime;Start-Sleep -Milliseconds 900}}
 $g.cpu=$c;$g.cpu_mean=[math]::Round(($c|Measure-Object -Average).Average,1);$g.cpu_max=($c|Measure-Object -Maximum).Maximum
 if($g.cpu_mean -gt 60){$g.reasons+='cpu'}
 $m=Get-CimInstance Win32_PerfFormattedData_PerfOS_Memory;$g.ram_avail_mib=[int64]$m.AvailableMBytes
 $g.ram_free_phys_mib=[math]::Round((Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory/1KB)
 if($g.ram_avail_mib -lt 3072){$g.reasons+='ram'}
 $d=Get-CimInstance Win32_LogicalDisk -Filter "DeviceID='C:'";$g.c_free_gib=[math]::Round($d.FreeSpace/1GB,2);$g.c_need_gib=$need
 if($g.c_free_gib -lt $need){$g.reasons+='disk'}
 $rx='^(pio|platformio|scons|xtensa.*|riscv32.*|cc1|cc1plus|collect2|ninja|cmake|msbuild|cl|esptool.*)\.exe$'
 $g.heavy=@(Get-CimInstance Win32_Process|?{$_.Name -match $rx -or ($_.Name -match '^pythonw?\.exe$' -and [string]$_.CommandLine -match 'platformio|scons|pio\.exe|esptool')}|%{$q=[string]$_.CommandLine;[ordered]@{pid=$_.ProcessId;name=$_.Name;cmd=$q.Substring(0,[math]::Min(160,$q.Length))}})
 if($g.heavy.Count -gt 0){$g.reasons+='heavy'}
 $g.ok=($g.reasons.Count -eq 0);$g}

$g=Gate 9.02;$g|ConvertTo-Json -Depth 12 -Compress;if(!$g.ok){exit 2};exit 0
