// Separate window to draw keep/remove polygons on the range image and edit the global mask.
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Window

Window {
    id: maskWindow
    title: qsTr("Scan mask editor — shared by scan shape")
    width: 960
    height: 720
    minimumWidth: 480
    minimumHeight: 360
    color: palette.window
    modality: Qt.ApplicationModal

    readonly property int tooltipDelayMs: 1000

    function resetPendingPolygonIfNeeded() {
        if (controller.maskPolygonPending)
            controller.discardPendingMaskPolygon()
        rangeView.clearPendingPolygon()
    }

    onVisibleChanged: {
        controller.setMaskEditorOpen(visible)
        if (!visible)
            resetPendingPolygonIfNeeded()
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 10
        spacing: 8

        RowLayout {
            Layout.fillWidth: true
            visible: false
            Label { text: qsTr("Preview dataset") }
            ComboBox {
                Layout.fillWidth: true
                model: controller.calibrationDatasetIds
                currentIndex: controller.maskPreviewDatasetIndex
                onActivated: controller.setMaskPreviewDatasetIndex(currentIndex)
            }
        }

        RowLayout {
            Layout.fillWidth: true
            Label { text: qsTr("Channel") }
            ComboBox {
                model: [qsTr("Range"), qsTr("Intensity")]
                currentIndex: controller.rangeChannel
                onActivated: controller.rangeChannel = currentIndex
            }
            Label {
                text: qsTr("Y stretch (×)")
                ToolTip.text: qsTr("Vertical scale multiplier on the range image (1 = native aspect).")
                ToolTip.delay: maskWindow.tooltipDelayMs
            }
            SpinBox {
                editable: true
                from: 1
                to: 8
                stepSize: 1
                value: Math.max(1, Math.min(8, Math.round(controller.rangeYStretch)))
                onValueModified: controller.rangeYStretch = value
            }
            Item { Layout.fillWidth: true }
        }

        ColormapRangeSlider {
            Layout.fillWidth: true
            dataMin: controller.rangeDataMin
            dataMax: controller.rangeDataMax
            rangeMin: controller.rangeColormapMin
            rangeMax: controller.rangeColormapMax
            onRangeLive: (minValue, maxValue) => controller.previewRangeColormapRange(minValue, maxValue)
            onRangeCommitted: (minValue, maxValue) => controller.commitRangeColormapRange(minValue, maxValue)
        }

        RowLayout {
            Layout.fillWidth: true
            Label { text: qsTr("Scan") }
            Slider {
                Layout.fillWidth: true
                from: 0
                to: Math.max(0, controller.maskPreviewScanCount - 1)
                value: controller.maskPreviewScanIndex
                onMoved: controller.setMaskPreviewScanIndex(Math.round(value))
            }
            Label { text: controller.maskPreviewScanCount > 0 ? (controller.maskPreviewScanIndex + 1) + " / " + controller.maskPreviewScanCount : "0 / 0" }
            Button { text: qsTr("Rotate 90°"); onClicked: controller.rotateMaskPreview() }
        }
        RowLayout {
            Layout.fillWidth: true
            Label { text: qsTr("Min range (m)") }
            SpinBox { editable: true; from: 0; to: 20000; stepSize: 1; value: Math.round(controller.maskMinRange * 10); textFromValue: v => v === 0 ? qsTr("Off") : (v / 10).toFixed(1); valueFromText: t => t === qsTr("Off") ? 0 : Math.round(Number(t) * 10); onValueModified: controller.setMaskMinRange(value / 10) }
            Label { text: qsTr("Max range (m)") }
            SpinBox { editable: true; from: 0; to: 20000; stepSize: 1; value: Math.round(controller.maskMaxRange * 10); textFromValue: v => v === 0 ? qsTr("Off") : (v / 10).toFixed(1); valueFromText: t => t === qsTr("Off") ? 0 : Math.round(Number(t) * 10); onValueModified: controller.setMaskMaxRange(value / 10) }
        }

        RowLayout {
            Layout.fillWidth: true
            Button {
                text: qsTr("Close polygon")
                enabled: rangeView.drawing
                onClicked: rangeView.closePolygon()
            }
            Button {
                text: qsTr("Undo vertex")
                enabled: rangeView.drawing
                onClicked: rangeView.undoVertex()
            }
            Button {
                text: qsTr("Cancel draw")
                enabled: rangeView.drawing
                onClicked: rangeView.cancelPolygon()
            }
            Button {
                text: qsTr("Keep")
                enabled: controller.maskPolygonPending
                onClicked: {
                    controller.applyPendingMaskKeep()
                    rangeView.clearPendingPolygon()
                }
                ToolTip.text: qsTr("Keep points inside the closed polygon (restore or include region).")
                ToolTip.delay: maskWindow.tooltipDelayMs
            }
            Button {
                text: qsTr("Remove")
                enabled: controller.maskPolygonPending
                onClicked: {
                    controller.applyPendingMaskRemove()
                    rangeView.clearPendingPolygon()
                }
                ToolTip.text: qsTr("Remove points inside the closed polygon (exclude region).")
                ToolTip.delay: maskWindow.tooltipDelayMs
            }
            Button {
                text: qsTr("Discard polygon")
                enabled: controller.maskPolygonPending
                onClicked: {
                    controller.discardPendingMaskPolygon()
                    rangeView.clearPendingPolygon()
                }
            }
        }

        RangeImageItem {
            id: rangeView
            objectName: "maskRangeView"
            Layout.fillWidth: true
            Layout.fillHeight: true
            Layout.minimumHeight: 120
            fillBounds: true
            image: controller.rangeImage
            maskData: controller.maskPreview
            maskWidth: controller.maskWidth
            maskHeight: controller.maskHeight
            rangeNativeWidth: controller.rangeImageNativeWidth
            rangeNativeHeight: controller.rangeImageNativeHeight
            maskController: controller
            previewRotation: controller.maskPreviewRotation
        }

        Label {
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            text: controller.maskPolygonPending
                ? qsTr("Polygon ready — click Keep or Remove to update the mask, then draw another if needed.")
                : (controller.scanMaskActive
                    ? (controller.maskPath.length > 0 ? (qsTr("Scan mask excludes points. File: ") + controller.maskPath)
                                                      : qsTr("Scan mask excludes points (unsaved edits)."))
                    : qsTr("No scan points excluded. Click to add vertices; finish with the green first vertex, double-click, or Close polygon."))
        }
    }
}
