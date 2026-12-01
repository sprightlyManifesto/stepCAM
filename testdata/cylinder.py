from cadquery import Workplane as WP
import cadquery as cq

a = WP("XZ").circle(5/2).extrude(20)
cq.exporters.export(a,"cylinder.step")