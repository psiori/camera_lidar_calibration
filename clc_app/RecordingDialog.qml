import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import Psiviz

Dialog {
    id: dialog
    title: qsTr("Create datasets from recording")
    modal: true
    anchors.centerIn: parent
    width: Math.min(1200, parent ? parent.width - 40 : 1200)
    height: Math.min(780, parent ? parent.height - 40 : 780)
    property string recordingId: ""
    property string imageDirectory: ""
    property string scanDirectory: ""
    property string intrinsicsPath: ""
    property var images: []
    property int imageIndex: 0
    property var match: ({ valid: false })
    property string dialogError: ""

    ListModel { id: selected }

    function openNew() {
        recordingId = ""
        imageDirectory = ""
        scanDirectory = ""
        intrinsicsPath = controller.intrinsicsPath
        images = []
        imageIndex = 0
        selected.clear()
        match = { valid: false }
        dialogError = ""
        open()
    }

    function openExisting() {
        const existing = controller.activeRecording()
        recordingId = existing.id
        imageDirectory = existing.images
        scanDirectory = existing.scans
        intrinsicsPath = controller.intrinsicsPath
        images = controller.recordingImages(imageDirectory)
        imageIndex = 0
        selected.clear()
        dialogError = ""
        for (const entry of existing.selections)
            selected.append(entry)
        open()
        updateMatch()
    }

    function updateMatch() {
        if (images.length === 0 || scanDirectory.length === 0) {
            match = { valid: false }
            return
        }
        match = controller.matchRecordingImage(images[imageIndex], scanDirectory, recordingId, association.currentIndex === 1)
        if (match.valid && !controller.previewRecordingScan(scanPreview, match.preview))
            match = { valid: false, error: qsTr("Unable to load the matched scan") }
        if (!match.valid)
            controller.previewRecordingScan(scanPreview, "")
    }

    onImageIndexChanged: updateMatch()
    onScanDirectoryChanged: updateMatch()

    footer: RowLayout {
        Item { Layout.fillWidth: true }
        Button { text: qsTr("Cancel"); onClicked: dialog.close() }
        Button {
            text: qsTr("Create datasets")
            onClicked: {
                const entries = []
                for (let i = 0; i < selected.count; ++i)
                    entries.push({ image: selected.get(i).image, interpolate: selected.get(i).interpolate })
                if (controller.applyRecording(recordingId, imageDirectory, scanDirectory, intrinsicsPath, entries))
                    dialog.close()
                else
                    dialog.dialogError = controller.statusMessage
            }
        }
    }

    ColumnLayout {
        anchors.fill: parent
        Label {
            Layout.fillWidth: true
            visible: dialog.dialogError.length > 0
            color: "#b3261e"
            wrapMode: Text.WordWrap
            text: dialog.dialogError
        }
        RowLayout {
            Label { text: qsTr("Images") }
            TextField { Layout.fillWidth: true; readOnly: true; text: dialog.imageDirectory }
            Button {
                text: qsTr("Browse…"); enabled: dialog.recordingId.length === 0
                onClicked: {
                    const path = controller.pickRecordingDirectory(qsTr("Image folder"), dialog.imageDirectory)
                    if (path.length && path !== dialog.imageDirectory) {
                        dialog.imageDirectory = path
                        selected.clear()
                        dialog.images = controller.recordingImages(path)
                        dialog.imageIndex = 0
                        dialog.updateMatch()
                    }
                }
            }
        }
        RowLayout {
            Label { text: qsTr("Scans") }
            TextField { Layout.fillWidth: true; readOnly: true; text: dialog.scanDirectory }
            Button {
                text: qsTr("Browse…"); enabled: dialog.recordingId.length === 0
                onClicked: {
                    const path = controller.pickRecordingDirectory(qsTr("Scan folder"), dialog.scanDirectory)
                    if (path.length && path !== dialog.scanDirectory) {
                        selected.clear()
                        dialog.scanDirectory = path
                    }
                }
            }
        }
        RowLayout {
            Label { text: qsTr("Intrinsics") }
            TextField { Layout.fillWidth: true; readOnly: true; text: dialog.intrinsicsPath }
            Button {
                text: qsTr("Browse…")
                onClicked: {
                    const path = controller.pickAddDatasetIntrinsics(dialog.intrinsicsPath)
                    if (path.length) dialog.intrinsicsPath = path
                }
            }
        }
        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            ZoomableImageView {
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.minimumWidth: 1
                Layout.preferredWidth: 1
                source: dialog.images.length ? "file://" + dialog.images[dialog.imageIndex] : ""
                clickEnabled: false
                showReticle: false
            }
            PointCloudScene {
                id: scanPreview
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.minimumWidth: 1
                Layout.preferredWidth: 1
                pointSize: 4
                opacity: dialog.match.valid ? 1 : 0
            }
            ColumnLayout {
                Layout.minimumWidth: 0
                Layout.preferredWidth: 230
                Layout.maximumWidth: 230
                Layout.fillHeight: true
                Label { text: qsTr("Selected images") }
                ListView {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    clip: true
                    model: selected
                    delegate: RowLayout {
                        required property int index
                        required property string image
                        required property bool interpolate
                        width: ListView.view.width
                        Button {
                            Layout.fillWidth: true
                            text: image.split('/').pop() + (interpolate ? " ↔" : "")
                            onClicked: {
                                const position = dialog.images.indexOf(image)
                                if (position >= 0) dialog.imageIndex = position
                                association.currentIndex = interpolate ? 1 : 0
                                dialog.updateMatch()
                            }
                        }
                        Button { text: "×"; onClicked: selected.remove(index) }
                    }
                }
            }
        }
        RowLayout {
            Layout.fillWidth: true
            Label { text: dialog.images.length ? dialog.images[dialog.imageIndex].split('/').pop() : ""; elide: Text.ElideLeft; Layout.fillWidth: true }
            Label { text: dialog.match.valid ? dialog.match.preview.split('/').pop() : ""; elide: Text.ElideLeft; Layout.fillWidth: true }
        }
        RowLayout {
            Layout.fillWidth: true
            Button { text: "◀"; enabled: dialog.imageIndex > 0; onClicked: dialog.imageIndex-- }
            Slider {
                Layout.fillWidth: true
                from: 0; to: Math.max(0, dialog.images.length - 1); stepSize: 1
                value: dialog.imageIndex
                onMoved: dialog.imageIndex = Math.round(value)
            }
            Button { text: "▶"; enabled: dialog.imageIndex + 1 < dialog.images.length; onClicked: dialog.imageIndex++ }
            Label { text: dialog.images.length ? (dialog.imageIndex + 1) + " / " + dialog.images.length : "0 / 0" }
        }
        RowLayout {
            Label { text: qsTr("Pose") }
            ComboBox {
                id: association
                model: [qsTr("Closest scan (stationary)"), qsTr("Interpolate between scans")]
                onCurrentIndexChanged: dialog.updateMatch()
            }
            Label {
                Layout.fillWidth: true
                elide: Text.ElideLeft
                text: dialog.match.valid ? qsTr("Scan offsets %1 s, %2 s").arg(dialog.match.beforeDelta.toFixed(3)).arg(dialog.match.afterDelta.toFixed(3)) : (dialog.match.error || qsTr("Choose an image and scans"))
            }
            Button {
                text: qsTr("Select image")
                enabled: dialog.match.valid && dialog.images.length > 0
                onClicked: {
                    const image = dialog.images[dialog.imageIndex]
                    for (let i = 0; i < selected.count; ++i) {
                        if (selected.get(i).image === image) {
                            selected.setProperty(i, "interpolate", association.currentIndex === 1)
                            return
                        }
                    }
                    selected.append({ image: image, interpolate: association.currentIndex === 1 })
                }
            }
        }
    }
}
