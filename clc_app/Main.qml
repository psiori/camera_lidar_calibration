// Main window: session paths, calibration workflow tabs, fusion/alignment actions, and 3D viewer layout.
import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Basic as Basic
import QtQuick.Layouts

ApplicationWindow {
    id: root
    width: 1400
    height: 900
    visible: true
    title: "Camera-LiDAR Calibration"

    MaskEditorWindow {
        id: maskEditor
        transientParent: root
    }

    ImageMaskEditorWindow {
        id: imageMaskEditor
        transientParent: root
    }

    AddDatasetDialog {
        id: addDatasetDialog
        parent: root.contentItem
    }
    RecordingDialog {
        id: recordingDialog
        parent: root.contentItem
    }

    readonly property int tooltipDelayMs: 1000

    /// Result of the last session Load/Save (cleared when any session-row button is pressed).
    property string sessionIoStatus: ""
    property bool sessionIoError: false

    function shortPath(path) {
        const parts = path.split(/[\\/]+/).filter(part => part.length > 0)
        return parts.length > 5 ? "…/" + parts.slice(-5).join("/") : path
    }

    function clearSessionIoStatus() {
        sessionIoStatus = ""
        sessionIoError = false
    }

    function resolveSessionDirectory() {
        return sessionDir.text.length > 0 ? sessionDir.text : controller.sessionDirectory
    }

    component TipRow: RowLayout {
        property string tip: ""
        HoverHandler { id: tipHover }
        ToolTip.visible: tipHover.hovered && tip.length > 0
        ToolTip.text: tip
        ToolTip.delay: root.tooltipDelayMs
    }

    Connections {
        target: controller
        function onScanTimeChanged() {
            timeUnit.currentIndex = controller.timeUnit
            timeOrigin.currentIndex = controller.timeOrigin
            scanDuration.text = controller.scanDuration > 0 ? String(controller.scanDuration) : ""
        }
        function onSessionLoaded() { onScanTimeChanged() }
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 12
        spacing: 8

        Label {
            text: "Camera-LiDAR calibration"
            font.bold: true
            font.pixelSize: 18
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            // Fixed slot so the spinner stays circular and the row height does not jump.
            Item {
                Layout.preferredWidth: 28
                Layout.preferredHeight: 28
                Layout.minimumWidth: 28
                Layout.minimumHeight: 28
                Layout.maximumWidth: 28
                Layout.maximumHeight: 28
                Layout.alignment: Qt.AlignVCenter
                BusyIndicator {
                    width: 28
                    height: 28
                    anchors.centerIn: parent
                    running: controller.busyWorking
                    visible: controller.busyWorking
                }
            }
            Button {
                text: qsTr("Cancel")
                visible: controller.busyWorking
                Layout.alignment: Qt.AlignVCenter
                onClicked: controller.cancelWorker()
                ToolTip.visible: hovered
                ToolTip.text: qsTr("Stop fusion or alignment in progress.")
                ToolTip.delay: root.tooltipDelayMs
            }
            Label {
                Layout.fillWidth: true
                Layout.alignment: Qt.AlignVCenter
                text: controller.statusMessage
            }
        }

        RowLayout {
            Layout.fillWidth: true
            enabled: !controller.automaticAlignmentRunning
            spacing: 4
            Repeater {
                model: ["Datasets", "Initial alignment", "Calibrate"]
                delegate: Button {
                    required property int index
                    required property string modelData
                    property bool selected: controller.mainWorkTab === index || (index === 0 && controller.inspectionMode)
                    text: modelData
                    checkable: true
                    checked: selected
                    Layout.fillWidth: true
                    Layout.preferredHeight: 36
                    onClicked: controller.setMainWorkTab(index)
                    background: Rectangle {
                        radius: 6
                        color: parent.selected ? "#3d5a80" : "#d8d8dc"
                        border.color: parent.selected ? "#2c4460" : "#a8a8b0"
                        border.width: parent.selected ? 2 : 1
                    }
                    contentItem: Text {
                        text: parent.text
                        font.bold: parent.selected
                        color: parent.selected ? "#ffffff" : "#303038"
                        horizontalAlignment: Text.AlignHCenter
                        verticalAlignment: Text.AlignVCenter
                    }
                }
            }
        }

        ColumnLayout {
          Layout.fillWidth: true
          spacing: 0
          Flickable {
            id: calibrationDatasetFlickable
            enabled: !controller.automaticAlignmentRunning
            Layout.fillWidth: true
            Layout.preferredHeight: calibrationDatasetRow.implicitHeight
            contentWidth: calibrationDatasetRow.implicitWidth
            contentHeight: height
            clip: true
            flickableDirection: Flickable.HorizontalFlick
          RowLayout {
            id: calibrationDatasetRow
            height: parent.height
            spacing: 6
            Label { text: "Calibration datasets:" }
            Repeater {
                model: controller.calibrationDatasetIds
                delegate: RowLayout {
                    required property int index
                    required property string modelData
                    readonly property bool datasetReady: {
                        controller.calibrationDatasetIds
                        return controller.isCalibrationDatasetReady(index)
                    }
                    spacing: 4
                    Label {
                        text: datasetReady ? "\u2713" : "\u2717"
                        color: datasetReady ? "#3dba5c" : "#d94444"
                        font.bold: true
                        font.pixelSize: 13
                        HoverHandler { id: datasetStatusHover }
                        ToolTip.visible: datasetStatusHover.hovered
                        ToolTip.text: {
                            controller.calibrationDatasetIds
                            return controller.calibrationDatasetTooltip(index)
                        }
                        ToolTip.delay: root.tooltipDelayMs
                    }
                    Basic.Button {
                        readonly property bool linked: {
                            controller.calibrationDatasetIds
                            return controller.calibrationDatasetLinked(index)
                        }
                        readonly property bool related: {
                            controller.calibrationDatasetIds
                            return !controller.inspectionMode && controller.activeCalibrationDatasetIndex !== index &&
                                controller.calibrationDatasetsLinked(index, controller.activeCalibrationDatasetIndex)
                        }
                        text: (linked ? "🔗 " : "") + modelData
                        checkable: true
                        checked: !controller.inspectionMode && controller.activeCalibrationDatasetIndex === index
                        enabled: controller.canChangeActiveCalibrationDataset
                            && (controller.mainWorkTab === 0 || controller.inspectionMode || datasetReady)
                        ToolTip.visible: hovered && !enabled
                        ToolTip.text: {
                            controller.calibrationDatasetIds
                            return controller.calibrationDatasetTooltip(index)
                        }
                        ToolTip.delay: root.tooltipDelayMs
                        background: Rectangle {
                            radius: 4
                            color: parent.checked ? "#3d5a80" : parent.related ? "#c9d9ed" : "#e3e3e7"
                            border.color: parent.checked || parent.related ? "#6888af" : "#a8a8b0"
                        }
                        contentItem: Text {
                            text: parent.text
                            color: parent.checked ? "white" : "#303038"
                            horizontalAlignment: Text.AlignHCenter
                            verticalAlignment: Text.AlignVCenter
                        }
                        onClicked: { if (controller.inspectionMode) controller.setMainWorkTab(0); controller.setActiveCalibrationDatasetIndex(index) }
                    }
                }
            }
            Button {
                text: "Add…"
                visible: controller.mainWorkTab === 0 || controller.inspectionMode
                enabled: controller.canChangeActiveCalibrationDataset
                onClicked: { addDatasetDialog.inspection = false; addDatasetDialog.open() }
            }
            Button {
                text: "Add recording…"
                visible: controller.mainWorkTab === 0 && !controller.inspectionMode
                enabled: controller.canChangeActiveCalibrationDataset
                onClicked: recordingDialog.openNew()
            }
            Button {
                text: "Edit recording…"
                visible: controller.mainWorkTab === 0 && !controller.inspectionMode &&
                         controller.calibrationDatasetLinked(controller.activeCalibrationDatasetIndex)
                enabled: controller.canChangeActiveCalibrationDataset
                onClicked: recordingDialog.openExisting()
            }
            Button {
                text: "Remove"
                visible: controller.mainWorkTab === 0 && !controller.inspectionMode
                enabled: controller.canChangeActiveCalibrationDataset
                onClicked: controller.removeActiveCalibrationDataset()
            }
          }
        }
          ScrollBar {
            Layout.fillWidth: true
            policy: ScrollBar.AsNeeded
            orientation: Qt.Horizontal
            size: calibrationDatasetFlickable.width / Math.max(1, calibrationDatasetFlickable.contentWidth)
            position: calibrationDatasetFlickable.visibleArea.xPosition
            active: hovered || pressed
            onPositionChanged: if (pressed) calibrationDatasetFlickable.contentX = position * calibrationDatasetFlickable.contentWidth
          }
        }

        RowLayout {
            enabled: !controller.automaticAlignmentRunning
            Layout.fillWidth: true
            visible: controller.mainWorkTab === 0 || controller.inspectionMode
            spacing: 6
            Label { text: "Inspection datasets:" }
            Repeater {
                model: controller.inspectionDatasetIds
                delegate: RowLayout {
                    required property int index
                    required property string modelData
                    readonly property bool ready: { controller.inspectionDatasetIds; return controller.isInspectionDatasetReady(index) }
                    spacing: 4
                    Label {
                        text: parent.ready ? "✓" : "✗"
                        color: parent.ready ? "#3dba5c" : "#d94444"
                        font.bold: true
                        HoverHandler { id: inspectionStatusHover }
                        ToolTip.visible: inspectionStatusHover.hovered
                        ToolTip.text: controller.inspectionDatasetTooltip(index)
                        ToolTip.delay: root.tooltipDelayMs
                    }
                    Button {
                        text: modelData
                        checkable: true
                        checked: controller.inspectionMode && controller.activeInspectionDatasetIndex === index
                        enabled: controller.canChangeActiveCalibrationDataset
                        onClicked: controller.setActiveInspectionDatasetIndex(index)
                    }
                }
            }
            Button { text: "Add…"; onClicked: { addDatasetDialog.inspection = true; addDatasetDialog.open() } }
            Button { text: "Remove"; visible: controller.inspectionMode; onClicked: controller.removeActiveInspectionDataset() }
        }

        SplitView {
            enabled: !controller.automaticAlignmentRunning
            Layout.fillWidth: true
            Layout.fillHeight: true
            orientation: Qt.Horizontal

            StackLayout {
                id: workPanels
                SplitView.minimumWidth: controller.mainWorkTab === 1 ? 460 : 360
                SplitView.preferredWidth: controller.mainWorkTab === 1 ? 680 : 400
                currentIndex: controller.inspectionMode ? 0 : controller.mainWorkTab

                // Datasets — controls only (3D view is shared on the right)
                ScrollView {
                    id: datasetsScroll
                    clip: true
                    rightPadding: Math.max(16, ScrollBar.vertical.implicitWidth) + 8
                    ColumnLayout {
                        width: datasetsScroll.availableWidth
                        spacing: 6
                        Repeater {
                            model: [
                                { label: "Image", path: controller.imagePath },
                                { label: "PCD", path: controller.pcdDirectory },
                                { label: "Intrinsics", path: controller.intrinsicsPath }
                            ]
                            delegate: RowLayout {
                                required property var modelData
                                Layout.fillWidth: true
                                Label { text: modelData.label + ":" }
                                Label {
                                    Layout.fillWidth: true
                                    Layout.minimumWidth: 0
                                    Layout.preferredWidth: 0
                                    elide: Text.ElideLeft
                                    text: root.shortPath(modelData.path)
                                    HoverHandler { id: pathHover }
                                    ToolTip.visible: pathHover.hovered && modelData.path.length > 0
                                    ToolTip.text: modelData.path
                                    ToolTip.delay: root.tooltipDelayMs
                                }
                            }
                        }
                        Label {
                            text: "PCD files: " + controller.pcdFileCount
                                 + (controller.fusionBlocked ? " (fusion blocked)" : "")
                        }
                        Label {
                            Layout.fillWidth: true
                            wrapMode: Text.WordWrap
                            visible: controller.fusionBlocked && controller.fusionBlockReason.length > 0
                            color: "#b3261e"
                            text: controller.fusionBlockReason
                        }
                        Label {
                            Layout.fillWidth: true
                            wrapMode: Text.WordWrap
                            visible: controller.activeDatasetIsSingleScan &&
                                (controller.inspectionMode || !controller.calibrationDatasetLinked(controller.activeCalibrationDatasetIndex))
                            text: "Single scan loaded: mask editing, fusion, and scan-time options are not used."
                            font.italic: true
                        }
                        Button {
                            visible: controller.inspectionMode
                            text: "Export colored PCD"
                            enabled: controller.pointCount > 0
                            onClicked: controller.exportInspectionColoredPcd()
                        }
                        GroupBox {
                            title: "Fusion"
                            Layout.fillWidth: true
                            enabled: !controller.busyWorking
                            ColumnLayout {
                                TipRow {
                                    tip: "CT integrator: sequential deskew and accumulate (default). CT-GICP SLAM: fixed-lag odometry merge."
                                    Label {
                                        text: "Fusion method"
                                        opacity: controller.activeDatasetIsSingleScan ? 0.45 : 1
                                    }
                                    ComboBox {
                                        Layout.fillWidth: true
                                        enabled: !controller.activeDatasetIsSingleScan
                                        model: ["CT integrator", "CT-GICP SLAM"]
                                        currentIndex: controller.fusionBackend
                                        onActivated: controller.fusionBackend = currentIndex
                                    }
                                }
                                TipRow {
                                    tip: "Output voxel size in meters (default 0.05, vlcal integrator). Downsampling after fusion or single-scan passthrough."
                                    Label { text: "Voxel (m)" }
                                    TextField {
                                        text: String(controller.fusionVoxelResolution)
                                        onEditingFinished: controller.fusionVoxelResolution = parseFloat(text)
                                    }
                                }
                                TipRow {
                                    tip: "Neighbors per point for covariance estimation (default 20, vlcal integrator)."
                                    Label { text: "K neighbors" }
                                    SpinBox {
                                        editable: true
                                        from: 2; to: 128
                                        value: controller.fusionKNeighbors
                                        onValueModified: controller.fusionKNeighbors = value
                                    }
                                }
                                GroupBox {
                                    title: "CT integrator"
                                    Layout.fillWidth: true
                                    visible: !controller.activeDatasetIsSingleScan && controller.fusionBackendIsIntegrator
                                    ColumnLayout {
                                        TipRow {
                                            tip: "OpenMP threads for integrator preprocessing and factors."
                                            Label { text: "Threads" }
                                            SpinBox {
                                                editable: true
                                                from: 1; to: 64
                                                value: controller.fusionNumThreads
                                                onValueModified: controller.fusionNumThreads = value
                                            }
                                        }
                                        TipRow {
                                            tip: "Max correspondence distance in meters (default 1.0, vlcal CT-GICP factor)."
                                            Label { text: "Max corr. (m)" }
                                            TextField {
                                                Layout.fillWidth: true
                                                text: String(controller.fusionMaxCorrespondence)
                                                onEditingFinished: controller.fusionMaxCorrespondence = parseFloat(text)
                                            }
                                        }
                                        TipRow {
                                            tip: "Per-scan point cap after subsampling (default 10000)."
                                            Label { text: "Target points" }
                                            SpinBox {
                                                editable: true
                                                from: 500; to: 200000
                                                value: controller.fusionTargetNumPoints
                                                onValueModified: controller.fusionTargetNumPoints = value
                                            }
                                        }
                                        TipRow {
                                            tip: "Minimum range when accumulating deskewed points into the output map (m, default 1.0). Not the iVox map spacing."
                                            Label { text: "Min range (m)" }
                                            TextField {
                                                text: String(controller.fusionMinDistance)
                                                onEditingFinished: controller.fusionMinDistance = parseFloat(text)
                                            }
                                        }
                                        TipRow {
                                            tip: "Scan-to-model iVox voxel leaf size (m, default 1.0). vlcal `iVox(1.0, …)`."
                                            Label { text: "Map iVox leaf (m)" }
                                            TextField {
                                                text: String(controller.fusionIntegratorIvoxResolution)
                                                onEditingFinished: controller.fusionIntegratorIvoxResolution = parseFloat(text)
                                            }
                                        }
                                        TipRow {
                                            tip: "Minimum spacing between points in the same integrator iVox cell (m, default 0.05). Distinct from min range filter."
                                            Label { text: "Map iVox spacing (m)" }
                                            TextField {
                                                text: String(controller.fusionIntegratorIvoxMinPointsDist)
                                                onEditingFinished: controller.fusionIntegratorIvoxMinPointsDist = parseFloat(text)
                                            }
                                        }
                                        TipRow {
                                            tip: "Levenberg–Marquardt iterations per outer loop per scan."
                                            Label { text: "LM iterations" }
                                            SpinBox {
                                                editable: true
                                                from: 1; to: 50
                                                value: controller.fusionLmMaxIterations
                                                onValueModified: controller.fusionLmMaxIterations = value
                                            }
                                        }
                                    }
                                }
                                GroupBox {
                                    title: "CT-GICP SLAM"
                                    Layout.fillWidth: true
                                    visible: !controller.activeDatasetIsSingleScan && !controller.fusionBackendIsIntegrator
                                    ColumnLayout {
                                        TipRow {
                                            tip: "OpenMP threads for multi-scan CT-GICP fusion (default 15)."
                                            Label { text: "Threads" }
                                            SpinBox {
                                                editable: true
                                                from: 1; to: 64
                                                value: controller.fusionNumThreads
                                                onValueModified: controller.fusionNumThreads = value
                                            }
                                        }
                                        TipRow {
                                            tip: "Max correspondence distance in meters for fusion (default 0.5)."
                                            Label { text: "Max corr. (m)" }
                                            TextField {
                                                Layout.fillWidth: true
                                                text: String(controller.fusionMaxCorrespondence)
                                                onEditingFinished: controller.fusionMaxCorrespondence = parseFloat(text)
                                            }
                                        }
                                        TipRow {
                                            tip: "Scan-to-model iVox resolution during odometry (m)."
                                            Label { text: "iVox (m)" }
                                            TextField {
                                                text: String(controller.fusionIvoxResolution)
                                                onEditingFinished: controller.fusionIvoxResolution = parseFloat(text)
                                            }
                                        }
                                        TipRow {
                                            tip: "LM iterations per scan insertion."
                                            Label { text: "LM iterations" }
                                            SpinBox {
                                                editable: true
                                                from: 1; to: 50
                                                value: controller.fusionLmMaxIterations
                                                onValueModified: controller.fusionLmMaxIterations = value
                                            }
                                        }
                                    }
                                }
                                Button {
                                    readonly property bool linkedRecording: !controller.inspectionMode &&
                                        controller.calibrationDatasetLinked(controller.activeCalibrationDatasetIndex)
                                    text: linkedRecording ? "Fuse recording" : "Run fusion"
                                    enabled: (!controller.activeDatasetIsSingleScan || linkedRecording)
                                        && !controller.fusionBlocked && !controller.busyWorking
                                    onClicked: controller.runFusion()
                                    ToolTip.visible: hovered
                                    ToolTip.text: controller.activeDatasetIsSingleScan && !linkedRecording
                                        ? "Not used for a single scan (the loaded cloud is used as-is)."
                                        : linkedRecording ? "Fuse scans for all datasets linked to this recording."
                                        : "Merge scans for the active dataset using the scan-shape mask and dataset scan-time settings."
                                    ToolTip.delay: root.tooltipDelayMs
                                }
                            }
                        }
                        GroupBox {
                            title: "Scan time"
                            Layout.fillWidth: true
                            enabled: !controller.busyWorking && (!controller.activeDatasetIsSingleScan ||
                                (!controller.inspectionMode && controller.calibrationDatasetLinked(controller.activeCalibrationDatasetIndex)))
                            opacity: enabled ? 1 : 0.45
                            ColumnLayout {
                                TipRow {
                                    tip: "Unit of per-point timestamps in the PCD (default nanoseconds for rotation-relative sweeps)."
                                    Label { text: "Time unit" }
                                    ComboBox {
                                        id: timeUnit
                                        Layout.fillWidth: true
                                        model: ["Seconds", "Nanoseconds"]
                                        currentIndex: controller.timeUnit
                                        onActivated: controller.timeUnit = currentIndex
                                    }
                                }
                                TipRow {
                                    tip: "ScanStart: times count from rotation/sweep start (use when angular gaps omit points but timestamps stay valid). FirstPoint: re-zero at the first stored point."
                                    Label { text: "Time origin" }
                                    ComboBox {
                                        id: timeOrigin
                                        Layout.fillWidth: true
                                        model: ["FirstPoint", "ScanStart"]
                                        currentIndex: controller.timeOrigin
                                        onActivated: controller.timeOrigin = currentIndex
                                    }
                                }
                                TipRow {
                                    tip: "Full sweep period in seconds; required for ScanStart deskew (normalize ns timestamps into [0, duration])."
                                    Label { text: "Duration (s)" }
                                    TextField {
                                        id: scanDuration
                                        Layout.fillWidth: true
                                        placeholderText: "e.g. 0.1"
                                        onEditingFinished: controller.scanDuration = parseFloat(text)
                                    }
                                }
                            }
                        }
                        GroupBox {
                            title: "Scan mask — shared by matching scan shape"
                            Layout.fillWidth: true
                            enabled: !controller.busyWorking
                            ColumnLayout {
                              RowLayout {
                                Button {
                                    text: "Edit mask…"
                                    enabled: !controller.activeDatasetIsSingleScan && !controller.busyWorking
                                    onClicked: maskEditor.show()
                                    ToolTip.visible: hovered
                                    ToolTip.text: controller.activeDatasetIsSingleScan
                                        ? "Mask editing is only for multi-scan fusion."
                                        : "Edit the mask shared by datasets with this scan shape."
                                    ToolTip.delay: root.tooltipDelayMs
                                }
                                Button { text: "Load"; onClicked: controller.loadMask() }
                                Button { text: "Browse…"; onClicked: controller.browseMaskFile() }
                                Button { text: "Save"; onClicked: controller.saveMask() }
                                Button { text: "Clear"; onClicked: controller.clearMask() }
                              }
                              Label {
                                  Layout.fillWidth: true
                                  wrapMode: Text.WordWrap
                                  text: controller.maskWidth > 0 && controller.maskHeight > 0
                                      ? (controller.maskWidth + " × " + controller.maskHeight + ": "
                                         + (controller.scanMaskActive ? "Scan mask excludes points." : "No scan points excluded."))
                                      : "Load scans to set a scan mask."
                              }
                            }
                        }
                        GroupBox {
                            title: "Image optimization mask — active dataset"
                            Layout.fillWidth: true
                            ColumnLayout {
                                Layout.fillWidth: true
                                spacing: 6
                                RowLayout {
                                    Layout.fillWidth: true
                                    Button {
                                        text: "Edit image mask…"
                                        enabled: controller.imagePath.length > 0
                                        onClicked: imageMaskEditor.show()
                                        ToolTip.visible: hovered
                                        ToolTip.text: "Exclude camera image regions from NID optimization for this dataset."
                                        ToolTip.delay: root.tooltipDelayMs
                                    }
                                    Button { text: "Load"; onClicked: controller.loadImageMask() }
                                    Button { text: "Browse…"; onClicked: controller.browseImageMaskFile() }
                                    Button { text: "Save"; onClicked: controller.saveImageMask() }
                                    Button { text: "Clear"; onClicked: controller.clearImageMask() }
                                }
                                Label {
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    text: controller.imageMaskPath.length > 0
                                        ? ("Mask: " + controller.imageMaskPath)
                                        : (controller.imageMaskActive
                                            ? "Image mask active (unsaved edits in session)."
                                            : "No image mask (all pixels used in NID).")
                                }
                            }
                        }
                        Button {
                            text: "Export fused PCD"
                            enabled: controller.pointCount > 0
                            onClicked: controller.exportFusedPcd()
                        }
                    }
                }

                // Initial alignment — image + correspondence (3D view is shared on the right)
                SplitView {
                    orientation: Qt.Horizontal
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    CameraImageItem {
                        SplitView.minimumWidth: 240
                        SplitView.preferredWidth: parent.width * 0.5
                        SplitView.fillHeight: true
                    }
                    ColumnLayout {
                        SplitView.minimumWidth: 220
                        SplitView.fillWidth: true
                        SplitView.fillHeight: true
                        spacing: 8
                        Label {
                            wrapMode: Text.WordWrap
                            Layout.fillWidth: true
                            text: controller.initialAlignmentMethod === 0
                                ? "Shift+click a 3D point and/or click the image (either order). Select a row to re-pick one side."
                                : "Find matches automatically across ready calibration datasets."
                        }
                        ColumnLayout {
                            Layout.fillWidth: true
                            enabled: !controller.busyWorking
                            Button {
                                Layout.fillWidth: true
                                text: "Manual"
                                checkable: true
                                checked: controller.initialAlignmentMethod === 0
                                onClicked: controller.setInitialAlignmentMethod(0)
                            }
                            Button {
                                Layout.fillWidth: true
                                text: "Automatic (ALIKED + LightGlue)"
                                checkable: true
                                checked: controller.initialAlignmentMethod === 1
                                onClicked: controller.setInitialAlignmentMethod(1)
                            }
                        }
                        RowLayout {
                            visible: controller.initialAlignmentMethod === 1
                            Layout.fillWidth: true
                            TextField {
                                Layout.fillWidth: true
                                placeholderText: "Model directory"
                                text: controller.automaticModelDirectory
                                enabled: !controller.busyWorking
                                onEditingFinished: controller.automaticModelDirectory = text
                            }
                            Button { text: "Browse…"; enabled: !controller.busyWorking; onClicked: controller.browseAutomaticModelDirectory() }
                        }
                        Button {
                            visible: controller.initialAlignmentMethod === 1
                            text: "Download models"
                            enabled: !controller.busyWorking
                            onClicked: controller.downloadAutomaticModels()
                        }
                        CheckBox {
                            visible: controller.initialAlignmentMethod === 1
                            text: "LiDAR mounted upside down"
                            checked: controller.lidarMountedUpsideDown
                            enabled: !controller.busyWorking
                            onClicked: controller.lidarMountedUpsideDown = checked
                            ToolTip.visible: hovered
                            ToolTip.text: "Rotate the LiDAR matching views by 180° around their viewing direction."
                            ToolTip.delay: root.tooltipDelayMs
                        }
                        Expansion {
                            title: "Automatic alignment settings"
                            expanded: false
                            visible: controller.initialAlignmentMethod === 1
                            Layout.fillWidth: true
                            RowLayout {
                                Label { text: "RANSAC iterations" }
                                TextField { text: String(controller.automaticRansacIterations); onEditingFinished: controller.automaticRansacIterations = parseInt(text) }
                            }
                            RowLayout {
                                Label { text: "Pixel threshold" }
                                TextField { text: String(controller.automaticPixelThreshold); onEditingFinished: controller.automaticPixelThreshold = parseFloat(text) }
                            }
                            RowLayout {
                                Label { text: "Minimum inliers" }
                                TextField { text: String(controller.automaticMinInliers); onEditingFinished: controller.automaticMinInliers = parseInt(text) }
                            }
                            RowLayout {
                                Label { text: "Minimum inlier fraction" }
                                TextField { text: String(controller.automaticMinFraction); onEditingFinished: controller.automaticMinFraction = parseFloat(text) }
                            }
                        }
                        Button {
                            text: controller.initialAlignmentMethod === 1
                                  ? "Run automatic alignment" : "Compute manual alignment"
                            enabled: controller.canComputeInitialAlignment && !controller.busyWorking
                            onClicked: controller.computeInitialAlignment()
                            ToolTip.visible: hovered
                            ToolTip.text: controller.initialAlignmentBlockReason.length > 0
                                ? controller.initialAlignmentBlockReason
                                : (controller.initialAlignmentMethod === 0
                                   ? "Estimate the shared transform from all correspondence pairs."
                                   : "Find matches and estimate a shared transform across ready datasets.")
                            ToolTip.delay: root.tooltipDelayMs
                        }
                        Label {
                            Layout.fillWidth: true
                            wrapMode: Text.WordWrap
                            visible: controller.initialAlignmentBlockReason.length > 0
                            text: controller.initialAlignmentBlockReason
                        }
                        Button {
                            text: "Clear active dataset pairs"
                            enabled: !controller.busyWorking
                            onClicked: controller.clearCorrespondences()
                        }
                        ListView {
                            Layout.fillWidth: true
                            Layout.fillHeight: true
                            clip: true
                            boundsBehavior: Flickable.StopAtBounds
                            ScrollBar.vertical: ScrollBar {
                                policy: ScrollBar.AlwaysOn
                            }
                            model: controller.correspondenceTable
                                delegate: Rectangle {
                                    required property var modelData
                                    width: ListView.view.width
                                    height: 36
                                    color: modelData.selected ? "#e8f0ff" : (modelData.editable ? "#ffffff" : "#f0f0f0")
                                    opacity: modelData.editable ? 1.0 : 0.75
                                    MouseArea {
                                        anchors.fill: parent
                                        z: -1
                                        enabled: modelData.globalIndex >= 0
                                        onClicked: controller.setSelectedCorrespondenceRow(modelData.globalIndex)
                                    }
                                    RowLayout {
                                        anchors.fill: parent
                                        anchors.margins: 6
                                        Label {
                                            Layout.fillWidth: true
                                            text: {
                                                if (modelData.pendingPick && modelData.pendingKind === "3d") {
                                                    return modelData.datasetId + "  (pending 3D)  x="
                                                        + modelData.x.toFixed(2) + " y=" + modelData.y.toFixed(2)
                                                        + " z=" + modelData.z.toFixed(2)
                                                }
                                                if (modelData.pendingPick) {
                                                    return modelData.datasetId + "  (pending image)  u="
                                                        + modelData.u.toFixed(1) + " v=" + modelData.v.toFixed(1)
                                                }
                                                return modelData.datasetId + "  u=" + modelData.u.toFixed(1)
                                                    + " v=" + modelData.v.toFixed(1)
                                            }
                                        }
                                        Button {
                                            text: "×"
                                            visible: modelData.editable || (modelData.pendingPick === true)
                                            onClicked: controller.deleteCorrespondenceRow(modelData.globalIndex)
                                        }
                                    }
                                }
                        }
                    }
                }

                // Calibrate
                ScrollView {
                    id: calibrateScroll
                    clip: true
                    rightPadding: Math.max(16, ScrollBar.vertical.implicitWidth) + 8
                    ColumnLayout {
                        width: calibrateScroll.availableWidth
                        spacing: 6
                        Label {
                            wrapMode: Text.WordWrap
                            Layout.fillWidth: true
                            text: "Session-global NID on all ready calibration datasets. Point density: Datasets tab, fusion voxel (default 1 cm)."
                        }
                        GroupBox {
                            title: "NID optimization"
                            Layout.fillWidth: true
                            ColumnLayout {
                                width: parent.width
                                spacing: 4
                                ComboBox {
                                    id: nidRegistration
                                    Layout.fillWidth: true
                                    model: ["BFGS (nid_bfgs)", "Nelder–Mead (nid_nelder_mead)"]
                                    currentIndex: controller.calibrationRegistrationType
                                    onActivated: controller.calibrationRegistrationType = currentIndex
                                    HoverHandler { id: regTipHover }
                                    ToolTip.visible: regTipHover.hovered
                                    ToolTip.text: "BFGS (default) or Nelder–Mead optimizer for each outer NID iteration."
                                    ToolTip.delay: root.tooltipDelayMs
                                }
                                TipRow {
                                    tip: "Histogram bins for mutual information cost (vlcal nid_bins)."
                                    Label { text: "NID bins" }
                                    SpinBox {
                                        editable: true
                                        from: 2; to: 256
                                        value: controller.calibrationNidBins
                                        onValueModified: controller.calibrationNidBins = value
                                    }
                                }
                                TipRow {
                                    tip: "Outer: max refinement loops. Inner: solver steps per outer iteration (BFGS or Nelder–Mead)."
                                    Label { text: "Outer iters" }
                                    SpinBox {
                                        editable: true
                                        from: 1; to: 1000
                                        Layout.preferredWidth: 100
                                        value: controller.calibrationMaxOuterIterations
                                        onValueModified: controller.calibrationMaxOuterIterations = value
                                    }
                                    Label { text: "Inner iters" }
                                    SpinBox {
                                        editable: true
                                        from: 1; to: 10000
                                        Layout.preferredWidth: 100
                                        value: controller.calibrationMaxInnerIterations
                                        onValueModified: controller.calibrationMaxInnerIterations = value
                                    }
                                }
                                TipRow {
                                    tip: "Stop outer loop when pose change between iterations is below these thresholds."
                                    Label { text: "Δtrans (m)" }
                                    TextField {
                                        Layout.preferredWidth: 80
                                        text: String(controller.calibrationDeltaTransThresh)
                                        onEditingFinished: controller.calibrationDeltaTransThresh = parseFloat(text)
                                    }
                                    Label { text: "Δrot (°)" }
                                    TextField {
                                        Layout.preferredWidth: 80
                                        text: String(controller.calibrationDeltaRotDeg)
                                        onEditingFinished: controller.calibrationDeltaRotDeg = parseFloat(text)
                                    }
                                }
                                CheckBox {
                                    text: "Disable Z-buffer culling"
                                    checked: controller.calibrationDisableZBufferCulling
                                    onToggled: controller.calibrationDisableZBufferCulling = checked
                                    HoverHandler { id: zCullTipHover }
                                    ToolTip.visible: zCullTipHover.hovered
                                    ToolTip.text: "Skip depth-buffer hidden-point removal before NID (more points, slower)."
                                    ToolTip.delay: root.tooltipDelayMs
                                }
                                TipRow {
                                    tip: "OpenMP threads for Nelder–Mead multi-dataset cost only; ignored by BFGS in current vlcal."
                                    Label { text: "Threads" }
                                    SpinBox {
                                        editable: true
                                        from: 1; to: 64
                                        value: controller.calibrationNumThreads
                                        enabled: controller.calibrationRegistrationType === 1
                                        opacity: enabled ? 1 : 0.45
                                        onValueModified: controller.calibrationNumThreads = value
                                    }
                                }
                                GroupBox {
                                    title: "Nelder–Mead"
                                    Layout.fillWidth: true
                                    enabled: controller.calibrationRegistrationType === 1
                                    opacity: enabled ? 1 : 0.45
                                    ColumnLayout {
                                        width: parent.width
                                        TipRow {
                                            tip: "Initial simplex step size for Nelder–Mead (vlcal nelder_mead_init_step)."
                                            Label { text: "Init step" }
                                            TextField {
                                                Layout.fillWidth: true
                                                text: String(controller.calibrationNelderMeadInitStep)
                                                onEditingFinished: controller.calibrationNelderMeadInitStep = parseFloat(text)
                                            }
                                        }
                                        TipRow {
                                            tip: "Nelder–Mead stop when simplex size falls below this (nelder_mead_convergence_criteria)."
                                            Label { text: "Convergence" }
                                            TextField {
                                                Layout.fillWidth: true
                                                text: String(controller.calibrationNelderMeadConvergence)
                                                onEditingFinished: controller.calibrationNelderMeadConvergence = parseFloat(text)
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        Button {
                            text: "Run alignment"
                            enabled: !controller.busyWorking
                            onClicked: controller.runAlignment()
                            ToolTip.visible: hovered
                            ToolTip.text: "Optimize camera–lidar extrinsic (NID) using ready calibration datasets, each dataset’s image mask, and settings above."
                            ToolTip.delay: root.tooltipDelayMs
                        }
                    }
                }


            }

            PointCloudViewerPane {
                id: sharedCloudViewer
                SplitView.minimumWidth: 280
                SplitView.fillWidth: true
            }
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TextField {
                id: sessionDir
                Layout.fillWidth: true
                enabled: !controller.busyWorking
                placeholderText: "Session directory"
                text: controller.sessionDirectory
                onEditingFinished: controller.sessionDirectory = text
            }
            RowLayout {
                spacing: 6
                enabled: !controller.busyWorking
                Button {
                    text: "…"
                    onClicked: {
                        root.clearSessionIoStatus()
                        controller.browseSessionDirectory()
                    }
                }
                Button {
                    text: "Load"
                    onClicked: {
                        root.clearSessionIoStatus()
                        if (controller.loadSession(root.resolveSessionDirectory())) {
                            root.sessionIoStatus = qsTr("Loaded successfully")
                            root.sessionIoError = false
                        } else {
                            root.sessionIoStatus = controller.statusMessage
                            root.sessionIoError = true
                        }
                    }
                }
                Button {
                    text: "Save"
                    onClicked: {
                        root.clearSessionIoStatus()
                        if (controller.saveSession(root.resolveSessionDirectory())) {
                            root.sessionIoStatus = qsTr("Saved successfully")
                            root.sessionIoError = false
                        } else {
                            root.sessionIoStatus = controller.statusMessage
                            root.sessionIoError = true
                        }
                    }
                }
                Label {
                    Layout.maximumWidth: 320
                    elide: Text.ElideRight
                    text: root.sessionIoStatus
                    color: root.sessionIoError ? "#c62828" : "#2e7d32"
                    opacity: root.sessionIoStatus.length > 0 ? 1 : 0
                }
            }
        }
    }
}
