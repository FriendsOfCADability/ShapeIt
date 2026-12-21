using CADability;
using CADability.UserInterface;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;

namespace ShapeIt;

/// <summary>
/// Periodically writes the open project to a backup file in the user's local application data
/// folder. The project itself is never touched: neither its <see cref="Project.FileName"/> nor its
/// <see cref="Project.IsModified"/> flag change, and the original file is never written.
/// <para>
/// Every opened project gets a session with a unique id. A session consists of the backup
/// (<c>&lt;name&gt;.&lt;id&gt;.autosave.cdb.json</c>) and a small metadata file
/// (<c>&lt;id&gt;.meta.json</c>) that records the original path, the time of the backup and how the
/// session ended:
/// <list type="bullet">
/// <item>the user saved the project: the session is deleted;</item>
/// <item>the user discarded the changes: the backup is kept as <see cref="AutoSaveState.Discarded"/>
/// and removed after <c>AutoSave.KeepDays</c> days;</item>
/// <item>the application crashed: the metadata still says <see cref="AutoSaveState.Running"/>, the
/// next start offers to restore it.</item>
/// </list>
/// </para>
/// This class does not depend on Avalonia: the owner calls <see cref="Tick"/> from a UI timer.
/// </summary>
internal sealed class AutoSaveManager
{
    private readonly Func<bool> isIdle;

    // the session of the currently open project
    private Project? project;
    private string sessionId = "";
    private string? backupPath; // null until the first backup of this session has been written
    private bool dirty; // changed since the last backup
    private DateTime? lastChangeUtc; // last modification of the project, null: never modified
    private DateTime lastBackupUtc;

    /// <param name="isIdle">True when a backup may be written now, i.e. no action is running.</param>
    public AutoSaveManager(Func<bool> isIdle)
    {
        this.isIdle = isIdle;
    }

    /// <summary>The folder that holds all backups.</summary>
    public static string Folder => Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ShapeIt", "AutoSave");

    /// <summary>Interval between two backups in minutes, 0 switches the automatic backup off.</summary>
    public static int IntervalMinutes => Math.Max(0, Settings.GlobalSettings.GetIntValue("AutoSave.Interval", 5));

    /// <summary>Discarded and restored backups older than this are deleted on start.</summary>
    public static int KeepDays => Math.Max(1, Settings.GlobalSettings.GetIntValue("AutoSave.KeepDays", 7));

    /// <summary>
    /// Adds the group "AutoSave" with the interval and the keep days to the global settings, so they can be
    /// edited on the settings page, unless it exists. The limits are not stored with the settings, so they are
    /// set again on every start.
    /// </summary>
    public static void EnsureSetting()
    {
        if (!Settings.GlobalSettings.ContainsSetting("AutoSave"))
        {
            Settings autoSave = new Settings("Setting.AutoSave");
            Settings.GlobalSettings.AddSetting("AutoSave", autoSave);
            autoSave.AddSetting("Interval", new IntegerProperty("Setting.AutoSave.Interval", "Interval") { IntegerValue = 5 });
            autoSave.AddSetting("KeepDays", new IntegerProperty("Setting.AutoSave.KeepDays", "KeepDays") { IntegerValue = 7 });
        }
        if (Settings.GlobalSettings.GetValue("AutoSave.Interval") is IntegerProperty interval) interval.SetMinMax(0, 1440, true);
        if (Settings.GlobalSettings.GetValue("AutoSave.KeepDays") is IntegerProperty keepDays) keepDays.SetMinMax(1, 365, true);
    }

    // ── Session handling ──────────────────────────────────────────────────

    /// <summary>Starts a new session for the project that has just been opened or created.</summary>
    public void OnProjectOpened(Project? opened)
    {
        if (opened == project) return;
        EndSession(project);
        project = opened;
        sessionId = Guid.NewGuid().ToString("N");
        backupPath = null;
        dirty = false;
        lastChangeUtc = null;
        lastBackupUtc = DateTime.UtcNow;
        if (project != null) project.ProjectModifiedEvent += OnProjectModified;
    }

    /// <summary>
    /// Ends the session of the project that is being closed. The frame raises ProjectClosedEvent
    /// twice when a file is opened, so this must be idempotent.
    /// </summary>
    public void OnProjectClosed(Project? closed) => EndSession(closed);

    /// <summary>
    /// Called when the main window closes, after the user has answered the "save changes?" question.
    /// </summary>
    public void OnApplicationClosing() => EndSession(project);

    private void EndSession(Project? closed)
    {
        if (closed == null || closed != project) return;
        project.ProjectModifiedEvent -= OnProjectModified;
        if (lastChangeUtc == null || WasSavedSinceLastChange())
        {
            DeleteSession(sessionId);
        }
        else
        {
            // the user discarded the changes: keep the latest state as a backup the user can open later
            if (dirty || backupPath == null) WriteBackup(AutoSaveState.Discarded);
            else WriteMeta(AutoSaveState.Discarded);
        }
        project = null;
        backupPath = null;
    }

    private void OnProjectModified(Project sender)
    {
        dirty = true;
        lastChangeUtc = DateTime.UtcNow;
    }

    // The project has been saved by the user, if the file it belongs to was written after the last
    // modification. This works for "Save", "Save as" and the "save changes?" question alike, without
    // hooking into the different code paths that write the file.
    private bool WasSavedSinceLastChange()
    {
        if (project == null || lastChangeUtc == null) return false;
        string fn = project.FileName;
        if (string.IsNullOrEmpty(fn) || !File.Exists(fn)) return false;
        return File.GetLastWriteTimeUtc(fn) >= lastChangeUtc.Value;
    }

    // ── Periodic backup ───────────────────────────────────────────────────

    /// <summary>Called regularly from a UI timer. Writes a backup when it is due.</summary>
    public void Tick()
    {
        if (project == null || lastChangeUtc == null) return;
        if (WasSavedSinceLastChange())
        {   // saved by the user: the backup is obsolete
            if (backupPath != null || dirty) DeleteSession(sessionId);
            backupPath = null;
            dirty = false;
            return;
        }
        int interval = IntervalMinutes;
        if (interval == 0 || !dirty) return;
        if (DateTime.UtcNow - lastBackupUtc < TimeSpan.FromMinutes(interval)) return;
        if (!isIdle()) return; // an action is running: its temporary objects must not be saved
        WriteBackup(AutoSaveState.Running);
    }

    /// <summary>
    /// Last resort when the application crashes. May be called from any thread; never throws.
    /// The metadata keeps the state <see cref="AutoSaveState.Running"/>, so the next start offers
    /// to restore the backup.
    /// </summary>
    public void SaveOnCrash()
    {
        try
        {
            if (project != null && lastChangeUtc != null && !WasSavedSinceLastChange()) WriteBackup(AutoSaveState.Running);
        }
        catch { /* best-effort */ }
    }

    // Serializes the project into the backup file. Uses JsonSerialize directly and not
    // Project.WriteToFile, which would redirect the project's FileName to the backup and reset
    // its IsModified flag.
    private bool WriteBackup(AutoSaveState state)
    {
        if (project == null) return false;
        try
        {
            Directory.CreateDirectory(Folder);
            string path = backupPath ?? Path.Combine(Folder, BaseName(project.FileName) + "." + sessionId + ".autosave.cdb.json");
            string tmp = path + ".tmp";
            using (Stream stream = File.Create(tmp))
            {
                new JsonSerialize().ToStream(stream, project, false);
            }
            // replace atomically, so a crash while writing never destroys the previous backup
            File.Move(tmp, path, true);
            backupPath = path;
            dirty = false;
            lastBackupUtc = DateTime.UtcNow;
            WriteMeta(state);
            return true;
        }
        catch (Exception ex)
        {
            Trace.WriteLine("AutoSave failed: " + ex.Message);
            return false;
        }
    }

    private void WriteMeta(AutoSaveState state)
    {
        if (backupPath == null || project == null) return;
        var info = new AutoSaveInfo
        {
            Id = sessionId,
            OriginalFile = string.IsNullOrEmpty(project.FileName) ? null : project.FileName,
            BackupFile = backupPath,
            SavedAt = DateTime.Now,
            State = state,
            ProcessId = Environment.ProcessId,
        };
        try
        {
            string metaPath = MetaPath(sessionId);
            File.WriteAllText(metaPath + ".tmp", JsonSerializer.Serialize(info));
            File.Move(metaPath + ".tmp", metaPath, true);
        }
        catch (Exception ex)
        {
            Trace.WriteLine("AutoSave meta failed: " + ex.Message);
        }
    }

    private static string BaseName(string? fileName)
    {
        if (string.IsNullOrEmpty(fileName)) return "unnamed";
        // strip the double extension .cdb.json
        string name = Path.GetFileNameWithoutExtension(fileName);
        if (name.EndsWith(".cdb", StringComparison.OrdinalIgnoreCase)) name = Path.GetFileNameWithoutExtension(name);
        return name;
    }

    private static string MetaPath(string id) => Path.Combine(Folder, id + ".meta.json");

    // ── Access to the stored backups ──────────────────────────────────────

    /// <summary>
    /// All backups except the one of the running session, newest first. Sessions of other
    /// ShapeIt instances that are still running are left out as well.
    /// </summary>
    public List<AutoSaveInfo> ListBackups()
    {
        var res = new List<AutoSaveInfo>();
        if (!Directory.Exists(Folder)) return res;
        foreach (string metaPath in Directory.GetFiles(Folder, "*.meta.json"))
        {
            AutoSaveInfo? info = ReadMeta(metaPath);
            if (info == null) continue;
            if (info.Id == sessionId) continue;
            if (info.State == AutoSaveState.Running && IsProcessAlive(info.ProcessId)) continue; // another instance
            res.Add(info);
        }
        return res.OrderByDescending(i => i.SavedAt).ToList();
    }

    /// <summary>Backups of sessions that ended by a crash and have not been offered yet.</summary>
    public List<AutoSaveInfo> CrashedSessions() => ListBackups().Where(i => i.State == AutoSaveState.Running).ToList();

    /// <summary>Changes the state of a stored backup, e.g. after its restoration has been offered.</summary>
    public static void SetState(AutoSaveInfo info, AutoSaveState state)
    {
        info.State = state;
        try { File.WriteAllText(MetaPath(info.Id), JsonSerializer.Serialize(info)); }
        catch { /* best-effort */ }
    }

    /// <summary>
    /// Opens the backup as a modified project with the original file name: the original file only
    /// changes when the user saves the restored project.
    /// </summary>
    public static Project? Restore(AutoSaveInfo info)
    {
        if (!File.Exists(info.BackupFile)) return null;
        Project restored = Project.ReadFromFile(info.BackupFile);
        if (restored == null) return null;
        restored.FileName = info.OriginalFile!; // null for a project that was never saved
        return restored;
    }

    /// <summary>Deletes the stored backup and its metadata.</summary>
    public static void DeleteSession(string id)
    {
        try
        {
            string metaPath = MetaPath(id);
            AutoSaveInfo? info = ReadMeta(metaPath);
            if (info != null && File.Exists(info.BackupFile)) File.Delete(info.BackupFile);
            // a backup without metadata (crash between the two writes) is found by its id
            if (Directory.Exists(Folder))
                foreach (string f in Directory.GetFiles(Folder, "*." + id + ".autosave.cdb.json*")) File.Delete(f);
            if (File.Exists(metaPath)) File.Delete(metaPath);
        }
        catch (Exception ex)
        {
            Trace.WriteLine("AutoSave delete failed: " + ex.Message);
        }
    }

    /// <summary>
    /// Removes backups that are no longer needed: discarded or restored ones older than
    /// <see cref="KeepDays"/>, and orphaned backup or temporary files.
    /// </summary>
    public void CleanUp()
    {
        if (!Directory.Exists(Folder)) return;
        try
        {
            DateTime limit = DateTime.Now.AddDays(-KeepDays);
            var knownBackups = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            foreach (string metaPath in Directory.GetFiles(Folder, "*.meta.json"))
            {
                AutoSaveInfo? info = ReadMeta(metaPath);
                if (info == null)
                {
                    if (File.GetLastWriteTime(metaPath) < limit) File.Delete(metaPath);
                    continue;
                }
                if (info.State != AutoSaveState.Running && info.SavedAt < limit) DeleteSession(info.Id);
                else knownBackups.Add(Path.GetFullPath(info.BackupFile));
            }
            foreach (string f in Directory.GetFiles(Folder))
            {
                if (f.EndsWith(".meta.json", StringComparison.OrdinalIgnoreCase)) continue;
                if (knownBackups.Contains(Path.GetFullPath(f))) continue;
                if (f.Contains("." + sessionId + ".")) continue;
                if (File.GetLastWriteTime(f) < limit) File.Delete(f);
            }
        }
        catch (Exception ex)
        {
            Trace.WriteLine("AutoSave clean up failed: " + ex.Message);
        }
    }

    private static AutoSaveInfo? ReadMeta(string metaPath)
    {
        try { return JsonSerializer.Deserialize<AutoSaveInfo>(File.ReadAllText(metaPath)); }
        catch { return null; }
    }

    private static bool IsProcessAlive(int pid)
    {
        if (pid == Environment.ProcessId) return true;
        try
        {
            using Process p = Process.GetProcessById(pid);
            // the id may have been reused by an unrelated process
            return !p.HasExited && p.ProcessName.StartsWith("ShapeIt", StringComparison.OrdinalIgnoreCase);
        }
        catch { return false; }
    }
}

/// <summary>How a session with a backup ended.</summary>
internal enum AutoSaveState
{
    /// <summary>The session is running, or the application crashed during it.</summary>
    Running,
    /// <summary>The user closed the project without saving the changes.</summary>
    Discarded,
    /// <summary>The application crashed; the restoration has already been offered.</summary>
    Crashed,
}

/// <summary>The metadata of a backup, stored as JSON next to it.</summary>
internal sealed class AutoSaveInfo
{
    public string Id { get; set; } = "";
    public string? OriginalFile { get; set; }
    public string BackupFile { get; set; } = "";
    public DateTime SavedAt { get; set; }
    public AutoSaveState State { get; set; }
    public int ProcessId { get; set; }
}
