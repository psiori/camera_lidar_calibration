// Modal dialog to pick image, lidar folder/file, and intrinsics for a new calibration dataset.
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Dialog {
    id: addDialog
    title: inspection ? qsTr("Add inspection dataset") : qsTr("Add calibration dataset")
    property bool inspection: false
    modal: true
    anchors.centerIn: parent
    width: Math.min(560, parent ? parent.width - 40 : 560)
    property string imagePath: ""
    property string lidarPath: ""
    property string intrinsicsPath: ""
    property string dialogError: ""
    function resetFields() {
        imagePath = controller.addDatasetDefaultImagePath
        lidarPath = controller.addDatasetDefaultLidarPath
        intrinsicsPath = controller.intrinsicsPath.length > 0
            ? controller.intrinsicsPath : controller.addDatasetDefaultIntrinsicsPath
        dialogError = ""
    }

    onAboutToShow: resetFields()

    footer: RowLayout {
        Item { Layout.fillWidth: true }
        Button { text: qsTr("Cancel"); onClicked: addDialog.close() }
        Button {
            text: qsTr("Add")
            onClicked: {
                inputFields.commitEdits()
                if (addDialog.inspection
                        ? controller.addInspectionDatasetFromPaths(addDialog.imagePath, addDialog.lidarPath, addDialog.intrinsicsPath)
                        : controller.addCalibrationDatasetFromPaths(addDialog.imagePath, addDialog.lidarPath, addDialog.intrinsicsPath)) {
                    addDialog.close()
                } else {
                    addDialog.dialogError = controller.statusMessage
                }
            }
        }
    }

    ColumnLayout {
        anchors.fill: parent
        spacing: 10

        Label {
            Layout.fillWidth: true
            visible: addDialog.dialogError.length > 0
            color: "#b3261e"
            wrapMode: Text.WordWrap
            text: addDialog.dialogError
        }

        Label {
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            text: qsTr("Choose inputs for a new dataset. Paths are fixed after you add the dataset.")
        }

        DatasetInputFields {
            id: inputFields
            Layout.fillWidth: true
            showIntrinsics: true
            imagePath: addDialog.imagePath
            lidarPath: addDialog.lidarPath
            intrinsicsPath: addDialog.intrinsicsPath
            onImagePathEdited: path => { addDialog.imagePath = path }
            onLidarPathEdited: path => { addDialog.lidarPath = path }
            onIntrinsicsPathEdited: path => { addDialog.intrinsicsPath = path }
        }
    }
}
