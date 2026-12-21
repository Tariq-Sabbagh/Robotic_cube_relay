# Appended by the bonus launch. The origin is the underside of the carrier.
DEF PAIR_TRAY Solid {
  translation -2.02 0.73 0.004
  name "two-cube carrier"
  contactMaterial "relay_cube"
  children [
    DEF TRAY_DECK Pose {
      translation 0 0 0.004
      children [
        Shape {
          appearance DEF TRAY_FINISH PBRAppearance { baseColor 0.23 0.24 0.25 roughness 1 metalness 0 }
          geometry Box { size 0.108 0.274 0.008 }
        }
      ]
    }
    DEF TRAY_HANDLE Pose {
      translation 0 0 0.035
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.78 0.035 0.68 roughness 1 metalness 0 }
          geometry Box { size 0.050 0.050 0.054 }
        }
      ]
    }
    DEF TRAY_FRONT Pose {
      translation 0.050 0 0.014
      children [ DEF TRAY_END Shape { appearance USE TRAY_FINISH geometry Box { size 0.008 0.274 0.012 } } ]
    }
    DEF TRAY_BACK Pose { translation -0.050 0 0.014 children [ USE TRAY_END ] }
    DEF TRAY_LEFT Pose {
      translation 0 0.132 0.014
      children [ DEF TRAY_SIDE Shape { appearance USE TRAY_FINISH geometry Box { size 0.100 0.008 0.012 } } ]
    }
    DEF TRAY_RIGHT Pose { translation 0 -0.132 0.014 children [ USE TRAY_SIDE ] }
    DEF TRAY_LEFT_POCKET Pose { translation 0 0.045 0.014 children [ USE TRAY_SIDE ] }
    DEF TRAY_RIGHT_POCKET Pose { translation 0 -0.045 0.014 children [ USE TRAY_SIDE ] }
  ]
  boundingObject Group {
    children [
      USE TRAY_DECK
      USE TRAY_HANDLE
      USE TRAY_FRONT
      USE TRAY_BACK
      USE TRAY_LEFT
      USE TRAY_RIGHT
      USE TRAY_LEFT_POCKET
      USE TRAY_RIGHT_POCKET
    ]
  }
  physics Physics { density -1 mass 0.105 centerOfMass [ 0 0 0.012 ] }
}
