// Read-only ENU scene. A sensor camera sees physical geometry only.
import QtQuick
import QtQuick3D
import QtQuick3D.AssetUtils

Item {
    id: root
    property var scene: ({})
    property var vehicle: null
    property var preview: null
    property var marks: []
    property real cursorTime: -1
    property var cloud: null
    property var trajectory: null
    property string mode: "自由"
    property var active: preview || vehicle
    property var optics: mode === "下视" ? scene.down : mode === "云台" ? scene.gimbal : null
    property bool onboard: optics !== null && optics !== undefined
    property bool cutaway: true
    property real yaw: -32
    property real tilt: -35
    property real radius: 1200
    property vector3d pivot: Qt.vector3d(0, 0, 0)
    property string loadError: loader.status === RuntimeLoader.Error ? loader.errorString : ""

    function resetView() {
        pivot = scene.focus || Qt.vector3d(0, 0, 0)
        radius = scene.range || 1200
        yaw = -32
        tilt = -35
    }

    component Solid: Model {
        required property var modelData
        source: modelData.shape
        scale: modelData.scale
        position: modelData.at
        rotation: modelData.rotation
        materials: DefaultMaterial {
            diffuseColor: modelData.color
            lighting: modelData.lit ? DefaultMaterial.FragmentLighting : DefaultMaterial.NoLighting
        }
    }
    component Plane: Node {
        required property var point
        visible: !!point && !root.onboard
        position: point ? point.at : Qt.vector3d(0, 0, 0)
        rotation: point ? point.rotation : Qt.quaternion(1, 0, 0, 0)
        Node {
            opacity: 0.24
            Repeater3D {
                model: root.scene.envelope
                delegate: Solid {}
            }
        }
        Repeater3D {
            model: root.scene.body
            delegate: Solid {}
        }
    }

    View3D {
        id: view
        anchors.centerIn: parent
        width: root.onboard ? Math.min(parent.width, parent.height * root.optics.aspect) : parent.width
        height: root.onboard ? width / root.optics.aspect : parent.height
        environment: SceneEnvironment {
            backgroundMode: SceneEnvironment.Color
            clearColor: "#e6edf3"
            antialiasingMode: root.onboard ? SceneEnvironment.NoAA : SceneEnvironment.MSAA
            antialiasingQuality: SceneEnvironment.High
        }
        camera: root.onboard ? sensor : orbit
        DirectionalLight {
            eulerRotation: Qt.vector3d(-52, -18, 15)
            ambientColor: "#999da8"
            brightness: 0.86
        }
        Node {
            position: root.mode === "跟随" && root.active ? root.active.at : root.pivot
            eulerRotation.y: root.mode === "跟随" ? -90 :
                             root.mode === "自由" ? root.yaw : 0
            Node {
                eulerRotation.x: root.mode === "俯视" ? -90 : root.mode === "侧视" ? -3 :
                                 root.mode === "跟随" ? -20 : root.tilt
                PerspectiveCamera {
                    id: orbit
                    z: root.mode === "跟随" ? 250 : root.radius
                    clipNear: 2
                    clipFar: 100000
                    fieldOfView: 43
                }
            }
        }
        Node {
            position: root.active ? root.active.at : Qt.vector3d(0, 0, 0)
            rotation: root.active ? root.active.rotation : Qt.quaternion(1, 0, 0, 0)
            FrustumCamera {
                id: sensor
                position: root.onboard ? root.optics.at : Qt.vector3d(0, 0, 0)
                rotation: root.onboard ? root.optics.rotation : Qt.quaternion(1, 0, 0, 0)
                clipNear: 2
                clipFar: 10000
                left: root.onboard ? root.optics.left * clipNear : -1
                right: root.onboard ? root.optics.right * clipNear : 1
                top: root.onboard ? root.optics.top * clipNear : 1
                bottom: root.onboard ? root.optics.bottom * clipNear : -1
            }
        }
        RuntimeLoader {
            id: loader
            source: root.scene.asset || ""
            scale: Qt.vector3d(100, 100, 100)
            position: root.scene.origin || Qt.vector3d(0, 0, 0)
        }
        Repeater3D {
            model: loader.status === RuntimeLoader.Success ? [] : root.scene.building
            delegate: Solid {
                // Cut away the nearer row for side and free inspection only.
                property bool active: root.cursorTime < 0 || !modelData.active ||
                                      (modelData.active[0] <= root.cursorTime && root.cursorTime < modelData.active[1])
                visible: !active ? false : !root.cutaway || !!modelData.fixed ? true :
                         root.mode === "侧视" ? z <= root.scene.focus.z :
                         root.mode === "自由" && root.tilt > -65 ?
                            (z - root.scene.focus.z) * Math.cos(root.yaw * Math.PI / 180) <= 0 : true
            }
        }
        Repeater3D {
            model: root.scene.targets
            delegate: Solid {}
        }
        Repeater3D {
            model: root.scene.textures
            delegate: Model {
                required property var modelData
                source: "#Rectangle"
                position: modelData.at
                rotation: modelData.rotation
                scale: modelData.scale
                materials: DefaultMaterial {
                    lighting: DefaultMaterial.NoLighting
                    diffuseMap: Texture {
                        source: modelData.url
                        generateMipmaps: true
                        mipFilter: Texture.Linear
                    }
                }
            }
        }
        Node {
            visible: !root.onboard
            Model {
                geometry: root.cloud || null
                materials: DefaultMaterial {
                    lighting: DefaultMaterial.NoLighting
                    diffuseColor: "#00c6e8"
                    pointSize: 4
                }
            }
            Model {
                geometry: root.trajectory || null
                materials: DefaultMaterial {
                    lighting: DefaultMaterial.NoLighting
                    diffuseColor: "#ce36b2"
                    lineWidth: 4
                }
            }
            Repeater3D {
                model: root.scene.guides
                delegate: Solid {}
            }
            Repeater3D {
                model: root.marks
                delegate: Solid {}
            }
        }
        Plane { point: root.vehicle }
        Plane { point: root.preview; opacity: 0.48 }
    }
    component Badge: Rectangle {
        required property var point
        required property string caption
        property bool below: false
        property vector3d projected: {
            // Read the orbit and viewport state so drag, zoom and resize reproject the label.
            if (!point || !orbit.scenePosition || !view.width || !view.height ||
                root.onboard || root.mode === "跟随")
                return Qt.vector3d(0, 0, -1)
            return view.mapFrom3DScene(point.at)
        }
        visible: projected.z > 0 && x > 0 && y > 0 &&
                 x + width < root.width && y + height < root.height
        x: projected.x - width / 2
        y: projected.y + (below ? 8 : -height - 10)
        width: txt.implicitWidth + 12
        height: txt.implicitHeight + 4
        radius: 4
        Text {
            id: txt
            anchors.centerIn: parent
            text: parent.caption
            color: "white"
            font.pixelSize: 11
            font.bold: true
        }
    }
    Repeater {
        model: root.scene.labels
        delegate: Badge {
            required property var modelData
            color: "#306557"
            point: modelData
            caption: modelData.text
            below: true
        }
    }
    Badge {
        color: "#0b7771"
        point: root.vehicle
        caption: "FCU"
    }
    Badge {
        color: "#216aba"
        point: root.preview
        caption: "预览"
    }

    MouseArea {
        anchors.fill: parent
        enabled: !root.onboard && root.mode !== "跟随"
        acceptedButtons: Qt.LeftButton | Qt.RightButton
        property real lastX
        property real lastY
        onPressed: mouse => {
            lastX = mouse.x
            lastY = mouse.y
        }
        onPositionChanged: mouse => {
            const dx = mouse.x - lastX
            const dy = mouse.y - lastY
            if (root.mode === "自由" && pressedButtons === Qt.LeftButton) {
                root.yaw -= dx * 0.35
                root.tilt = Math.max(-90, Math.min(-1, root.tilt - dy * 0.3))
            } else {
                const delta = orbit.right.times(-dx).plus(orbit.up.times(dy))
                root.pivot = root.pivot.plus(delta.times(0.8 * root.radius / height))
            }
            lastX = mouse.x
            lastY = mouse.y
        }
        onWheel: wheel => {
            root.radius = Math.max(40, Math.min(45000, root.radius * Math.pow(0.85, wheel.angleDelta.y / 120)))
        }
        onDoubleClicked: root.resetView()
    }
    Rectangle {
        anchors.fill: parent
        visible: root.onboard && !root.active
        color: "#e6edf3"
        Text { anchors.centerIn: parent; text: "缺少位姿"; color: "#526076" }
    }
}
