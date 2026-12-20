using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Platform.Storage;
using CADability.UserInterface;
using System;
using System.IO;
using System.Linq;

namespace ShapeIt;

/// <summary>
/// Lists the backups written by <see cref="AutoSaveManager"/> (discarded changes and crashed
/// sessions). The dialog returns the backup to open, or null.
/// </summary>
internal sealed class AutoSaveWindow : Window
{
    private readonly AutoSaveManager manager;
    private readonly ListBox list;
    private readonly Button openButton;
    private readonly Button deleteButton;

    public AutoSaveWindow(AutoSaveManager manager)
    {
        this.manager = manager;
        Title = StringTable.GetString("AutoSave.Dialog.Title");
        Width = 720;
        Height = 420;
        MinWidth = 420;
        MinHeight = 240;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;

        var hint = new TextBlock
        {
            Text = StringTable.GetFormattedString("AutoSave.Dialog.Hint", AutoSaveManager.KeepDays.ToString()),
            TextWrapping = Avalonia.Media.TextWrapping.Wrap,
            Margin = new Thickness(0, 0, 0, 8),
        };

        list = new ListBox();
        list.SelectionChanged += (_, _) => UpdateButtons();
        list.DoubleTapped += (_, _) => OpenSelected();

        openButton = new Button { Content = StringTable.GetString("AutoSave.Dialog.Open") };
        openButton.Click += (_, _) => OpenSelected();
        deleteButton = new Button { Content = StringTable.GetString("AutoSave.Dialog.Delete") };
        deleteButton.Click += (_, _) => DeleteSelected();
        var folderButton = new Button { Content = StringTable.GetString("AutoSave.Dialog.Folder") };
        folderButton.Click += async (_, _) =>
        {
            Directory.CreateDirectory(AutoSaveManager.Folder);
            await Launcher.LaunchDirectoryInfoAsync(new DirectoryInfo(AutoSaveManager.Folder));
        };
        var closeButton = new Button { Content = StringTable.GetString("AutoSave.Dialog.Close"), IsCancel = true };
        closeButton.Click += (_, _) => Close(null);

        var buttons = new StackPanel
        {
            Orientation = Orientation.Horizontal,
            HorizontalAlignment = HorizontalAlignment.Right,
            Spacing = 8,
            Margin = new Thickness(0, 8, 0, 0),
            Children = { openButton, deleteButton, folderButton, closeButton },
        };

        var root = new DockPanel { Margin = new Thickness(12) };
        DockPanel.SetDock(hint, Dock.Top);
        DockPanel.SetDock(buttons, Dock.Bottom);
        root.Children.Add(hint);
        root.Children.Add(buttons);
        root.Children.Add(list);
        Content = root;

        Refresh();
    }

    /// <summary>The name shown for a backup: the original file name, or "unnamed".</summary>
    public static string DisplayName(AutoSaveInfo info)
    {
        if (string.IsNullOrEmpty(info.OriginalFile)) return StringTable.GetString("AutoSave.Unnamed");
        string name = Path.GetFileName(info.OriginalFile);
        return name.EndsWith(".cdb.json", StringComparison.OrdinalIgnoreCase) ? name[..^".cdb.json".Length] : name;
    }

    private void Refresh()
    {
        list.ItemsSource = manager.ListBackups().Select(info => new ListBoxItem
        {
            Tag = info,
            Content = new StackPanel
            {
                Margin = new Thickness(0, 2),
                Children =
                {
                    new TextBlock
                    {
                        Text = DisplayName(info) + "    " + info.SavedAt.ToString("g") + "    "
                            + StringTable.GetString(info.State == AutoSaveState.Discarded ? "AutoSave.State.Discarded" : "AutoSave.State.Crashed"),
                        FontWeight = Avalonia.Media.FontWeight.SemiBold,
                    },
                    new TextBlock
                    {
                        Text = info.OriginalFile ?? info.BackupFile,
                        FontSize = 11,
                        Opacity = 0.7,
                    },
                },
            },
        }).ToList();
        UpdateButtons();
    }

    private AutoSaveInfo? Selected => (list.SelectedItem as ListBoxItem)?.Tag as AutoSaveInfo;

    private void UpdateButtons()
    {
        openButton.IsEnabled = deleteButton.IsEnabled = Selected != null;
    }

    private void OpenSelected()
    {
        if (Selected is AutoSaveInfo info) Close(info);
    }

    private void DeleteSelected()
    {
        if (Selected is not AutoSaveInfo info) return;
        AutoSaveManager.DeleteSession(info.Id);
        Refresh();
    }
}
