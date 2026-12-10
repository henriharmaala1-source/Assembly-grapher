Set sh  = CreateObject("WScript.Shell")
Set fso = CreateObject("Scripting.FileSystemObject")
dir     = Left(WScript.ScriptFullName, InStrRev(WScript.ScriptFullName, "\"))
script  = dir & "gui_main.py"
logFile = dir & "vbs_launcher.log"
user    = sh.ExpandEnvironmentStrings("%USERPROFILE%")
local   = sh.ExpandEnvironmentStrings("%LOCALAPPDATA%")

' ── logging helper ─────────────────────────────────────────────────────────
Sub Log(msg)
    Dim f
    Set f = fso.OpenTextFile(logFile, 8, True)   ' 8 = append
    f.WriteLine Now & "  " & msg
    f.Close
End Sub

Log "=== AssemblyGrapher launcher started ==="
Log "Script: " & script

' ── helper: run python -c "..." and return exit code ───────────────────────
' The app cannot start without networkx and tkinter, and STEP import needs
' OCP (pip install cadquery) — require all three.
Function HasDeps(pyExe)
    On Error Resume Next
    Dim ret
    ret = sh.Run("""" & pyExe & """ -c ""import OCP.STEPControl, networkx, tkinter""", 0, True)
    If Err.Number <> 0 Then ret = 1
    On Error GoTo 0
    HasDeps = (ret = 0)
End Function

' ── build ordered list of python.exe / pythonw.exe candidates ──────────────
' Prefer pythonw (no console flicker) but also keep python as backup.
' Static list — conda candidates first so existing environments win,
' plain Python installs last.

Dim allPy(199)
Dim nPy : nPy = 0

Sub AddPy(p)
    Dim j
    If nPy > 199 Then Exit Sub
    If Not fso.FileExists(p) Then Exit Sub
    For j = 0 To nPy - 1
        If LCase(allPy(j)) = LCase(p) Then Exit Sub
    Next
    allPy(nPy) = p
    nPy = nPy + 1
End Sub

' Add pythonw/python of a conda base AND of every named env under it
' (cadquery is usually installed into a named env, not base).
Sub AddCondaRoot(root)
    Dim envDir, envFolder
    AddPy root & "\pythonw.exe"
    AddPy root & "\python.exe"
    envDir = root & "\envs"
    If fso.FolderExists(envDir) Then
        For Each envFolder In fso.GetFolder(envDir).SubFolders
            AddPy envFolder.Path & "\pythonw.exe"
            AddPy envFolder.Path & "\python.exe"
        Next
    End If
End Sub

' ── 1a. Ask each conda.exe for its base path ───────────────────────────────
Dim condaExes(11)
condaExes(0)  = user  & "\miniforge3\Scripts\conda.exe"
condaExes(1)  = user  & "\mambaforge\Scripts\conda.exe"
condaExes(2)  = user  & "\miniconda3\Scripts\conda.exe"
condaExes(3)  = user  & "\anaconda3\Scripts\conda.exe"
condaExes(4)  = local & "\miniforge3\Scripts\conda.exe"
condaExes(5)  = local & "\mambaforge\Scripts\conda.exe"
condaExes(6)  = local & "\miniconda3\Scripts\conda.exe"
condaExes(7)  = local & "\anaconda3\Scripts\conda.exe"
condaExes(8)  = "C:\miniforge3\Scripts\conda.exe"
condaExes(9)  = "C:\miniconda3\Scripts\conda.exe"
condaExes(10) = "C:\ProgramData\miniforge3\Scripts\conda.exe"
condaExes(11) = "C:\ProgramData\miniconda3\Scripts\conda.exe"

Dim ci
For ci = 0 To 11
    If fso.FileExists(condaExes(ci)) Then
        Log "Found conda: " & condaExes(ci)
        On Error Resume Next
        Dim oExec : Set oExec = sh.Exec("""" & condaExes(ci) & """ info --base")
        If Err.Number = 0 Then
            Dim base : base = ""
            Do While Not oExec.StdOut.AtEndOfStream
                Dim ln : ln = Trim(oExec.StdOut.ReadLine())
                If ln <> "" Then base = ln
            Loop
            If base <> "" Then
                Log "  conda base: " & base
                AddCondaRoot base
            End If
        End If
        On Error GoTo 0
    End If
Next

' Conda roots that conda.exe was not found for (env folders still usable)
Dim rootName
For Each rootName In Array("miniforge3", "mambaforge", "miniconda3", "anaconda3")
    AddCondaRoot user & "\" & rootName
    AddCondaRoot local & "\" & rootName
    AddCondaRoot "C:\" & rootName
    AddCondaRoot "C:\ProgramData\" & rootName
Next

' ── 1b. Pythons on PATH (also picks up an activated venv) ──────────────────
On Error Resume Next
Dim wExec : Set wExec = sh.Exec("cmd /c where pythonw python 2>nul")
If Err.Number = 0 Then
    Do While Not wExec.StdOut.AtEndOfStream
        Dim wl : wl = Trim(wExec.StdOut.ReadLine())
        If wl <> "" And InStr(LCase(wl), "windowsapps") = 0 Then AddPy wl
    Loop
End If
On Error GoTo 0

' ── 1c. Static fallback paths (python.org installs) ────────────────────────
Dim ver
For Each ver In Array("314", "313", "312", "311", "310")
    AddPy local & "\Programs\Python\Python" & ver & "\pythonw.exe"
    AddPy local & "\Programs\Python\Python" & ver & "\python.exe"
    AddPy "C:\Program Files\Python" & ver & "\pythonw.exe"
    AddPy "C:\Program Files\Python" & ver & "\python.exe"
    AddPy "C:\Python" & ver & "\pythonw.exe"
Next

Log "Total candidates found: " & nPy

' ── 2. Pick the FIRST candidate that has OCP (cadquery-ocp) installed ───────
Dim chosen  : chosen  = ""
Dim fallback: fallback = ""

Dim k
For k = 0 To nPy - 1
    Dim py : py = allPy(k)
    Log "Testing: " & py
    If HasDeps(py) Then
        Log "  -> OCP + networkx + tkinter OK — using this Python"
        chosen = py
        Exit For
    Else
        Log "  -> missing OCP, networkx or tkinter"
        If fallback = "" Then fallback = py   ' keep first available as last resort
    End If
Next

' ── 3. Fall back if no Python has OCP ──────────────────────────────────────
If chosen = "" Then
    If fallback <> "" Then
        chosen = fallback
        Log "WARNING: no Python with OCP + networkx found — falling back to " & fallback
        Log "  STEP import will not work. Run: pip install cadquery networkx"
        MsgBox "No Python installation with the required packages was found." & vbCrLf & vbCrLf & _
               "Starting with: " & fallback & vbCrLf & _
               "STEP import will not work (and the app may not start)." & vbCrLf & vbCrLf & _
               "Fix: run in a terminal" & vbCrLf & "    pip install cadquery networkx" & vbCrLf & vbCrLf & _
               "Details: " & logFile, vbExclamation, "Assembly Grapher"
    Else
        ' Last resort: use Windows py launcher
        Log "WARNING: no Python found at all — using 'py' launcher"
    End If
End If

' ── 4. Launch ───────────────────────────────────────────────────────────────
Log "Launching: " & chosen & " " & script
If chosen <> "" Then
    sh.Run """" & chosen & """ """ & script & """", 0, False
Else
    sh.Run "py """ & script & """", 0, False
End If
