using System;
using CADability.Substitutes;

namespace CADability
{
    /// <summary>
    /// The coordinate system in which the user enters and reads point and vector coordinates.
    /// The values themselves are always stored in the global (absolute) system; this mode only
    /// affects how they are presented and how typed text is interpreted.
    /// </summary>
    public enum CoordinateSystemMode
    {
        /// <summary>
        /// The absolute, global coordinate system of the model.
        /// </summary>
        Global,
        /// <summary>
        /// The system defined by the drawing plane of the active view (origin, x/y-direction and normal).
        /// </summary>
        DrawingPlane
    }

    /// <summary>
    /// Implemented by property entries whose display depends on the <see cref="CoordinateSystemMode"/>
    /// (e.g. <see cref="GeoPointProperty"/>, <see cref="GeoVectorProperty"/>). The property page shows a
    /// small badge for such entries; clicking it calls <see cref="IPropertyEntry.ButtonClicked(PropertyEntryButton)"/>
    /// with <see cref="PropertyEntryButton.coordinateSystem"/>.
    /// </summary>
    public interface ICoordinateSystemEntry
    {
        /// <summary>
        /// The coordinate system currently used by this entry.
        /// </summary>
        CoordinateSystemMode CoordinateSystem { get; }
        /// <summary>
        /// False, if this entry is bound to a fixed coordinate system and the user cannot switch it.
        /// </summary>
        bool CoordinateSystemSwitchable { get; }
    }

    /// <summary>
    /// Central access to the application wide coordinate system mode. The mode is stored in the
    /// global setting "Formatting.System" (Local | Absolute | Both), so it is persisted with the settings.
    /// "Local" maps to <see cref="CoordinateSystemMode.DrawingPlane"/>, everything else to <see cref="CoordinateSystemMode.Global"/>.
    /// </summary>
    public static class CoordinateSystemSetting
    {
        /// <summary>
        /// Name of the global setting that holds the mode.
        /// </summary>
        public const string SettingName = "Formatting.System";
        private const int localIndex = 0;
        private const int absoluteIndex = 1;

        /// <summary>
        /// Color used to mark the drawing plane system, both in the property page badge and for the
        /// axis cross in the view, so the user can visually connect the two.
        /// </summary>
        public static readonly Color DrawingPlaneColor = Color.FromArgb(255, 230, 120, 0);

        /// <summary>
        /// Raised after <see cref="SetMode(IFrame, CoordinateSystemMode)"/> changed the mode.
        /// </summary>
        public static event Action<IFrame, CoordinateSystemMode> ModeChanged;

        /// <summary>
        /// Returns the current coordinate system mode.
        /// </summary>
        public static CoordinateSystemMode GetMode(IFrame frame)
        {
            object setting = frame != null ? frame.GetSetting(SettingName) : Settings.GlobalSettings.GetValue(SettingName);
            if (setting is MultipleChoiceSetting mcs && mcs.CurrentSelection >= 0)
            {
                return mcs.CurrentSelection == localIndex ? CoordinateSystemMode.DrawingPlane : CoordinateSystemMode.Global;
            }
            return CoordinateSystemMode.DrawingPlane; // default of the setting is "Local"
        }

        /// <summary>
        /// Sets the coordinate system mode, repaints the views (the active system's axis cross is highlighted)
        /// and notifies listeners via <see cref="ModeChanged"/>.
        /// </summary>
        public static void SetMode(IFrame frame, CoordinateSystemMode mode)
        {
            if (GetMode(frame) == mode) return;
            object setting = frame != null ? frame.GetSetting(SettingName) : Settings.GlobalSettings.GetValue(SettingName);
            if (setting is MultipleChoiceSetting mcs)
            {
                mcs.CurrentSelection = mode == CoordinateSystemMode.DrawingPlane ? localIndex : absoluteIndex;
            }
            if (frame != null)
            {
                foreach (IView view in frame.AllViews)
                {
                    view.InvalidateAll();
                }
            }
            ModeChanged?.Invoke(frame, mode);
        }

        /// <summary>
        /// Switches between <see cref="CoordinateSystemMode.Global"/> and <see cref="CoordinateSystemMode.DrawingPlane"/>.
        /// </summary>
        public static void Toggle(IFrame frame)
        {
            SetMode(frame, GetMode(frame) == CoordinateSystemMode.Global ? CoordinateSystemMode.DrawingPlane : CoordinateSystemMode.Global);
        }

        /// <summary>
        /// Returns the plane that defines the coordinate system for <paramref name="mode"/>:
        /// the drawing plane of the active view or the global xy-plane.
        /// </summary>
        public static Plane GetPlane(IFrame frame, CoordinateSystemMode mode)
        {
            if (mode == CoordinateSystemMode.DrawingPlane && frame?.ActiveView?.Projection != null)
            {
                return frame.ActiveView.Projection.DrawingPlane;
            }
            return Plane.XYPlane;
        }

        /// <summary>
        /// True, if the drawing plane differs from the global xy-plane in origin or orientation, i.e. if the
        /// two systems actually yield different coordinates.
        /// </summary>
        public static bool DrawingPlaneDiffersFromGlobal(Plane drawingPlane)
        {
            return !Precision.IsEqual(drawingPlane.Location, GeoPoint.Origin)
                || !Precision.SameNotOppositeDirection(drawingPlane.DirectionX, GeoVector.XAxis)
                || !Precision.SameNotOppositeDirection(drawingPlane.DirectionY, GeoVector.YAxis);
        }
    }
}
