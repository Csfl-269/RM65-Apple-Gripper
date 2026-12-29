// V4 DualRail | millimetres | 32 screws | 8 M3 nuts + 6 M4 nuts | 304 stainless
general=false;
gap=general ? 41.6 : 80;
shaft=22.5; // Tip Z=82.5, 4.0 above the flat cover
show_cover=true;
show_fruit=false;
$fn=64;
M=32;
B=22;
rail_x=24.5;
rows=[-40:20:40];
// Stroke 66.4, apple 38.8-105.2, flat 0.4-66.8. Solid 6 x 10 tenon in 7.2 mm slot.
// Flat rail seat Z=78.5, split Z=65, pins at (+/-21,+/-53.3).
d=(gap-(general ? 41.6 : 80))/2;
angle=180/12+d/6*180/PI;
assert(d>=-20.60001 && d<=12.60001);


module box(x,X,y,Y,z,Z) {translate([x,y,z]) cube([X-x,Y-y,Z-z]);}
module drill(x,y,z,Z,D) {translate([x,y,z]) cylinder(h=Z-z,d=D);}
module rail(){
  difference(){
    box(-4.5,4.5,-50,50,78.5,85);
    for(y=rows){
      drill(0,y,78,86,3.4);
      drill(0,y,81.5,86,6);
    }
  }
}
module block(){
  for(i=[-1,0,1]) color(i==0 ? "SlateGray" : "SeaGreen")
    difference(){
      translate([0,B+i*12.45,0]) rotate([90,0,0])
        linear_extrude(height=i==0 ? 20.9 : 4,center=true)
          polygon([[-10,80.5],[10,80.5],[10,88],[9.5,88.5],[-9.5,88.5],[-10,88]]);
      box(-4.65,4.65,B-21,B+21,80,85.15);
      for(x=[-7.5,7.5],y=[B-5,B+5]) drill(x,y,85.5,89,2.5);
    }
}

color("DarkSlateGray") import("STL/1_rm65_flange_base.stl");
// 4 x M4×55, AF7 nuts in AF7.2 vertical pockets Z=55.8..65
// 57 x 63 base, 71 x 116 deck and cover. XY flare ends at 35.5, 49. Jaw 8 has a flat 22.0 x 30 mm face with square edges and R5.5 upper corners in XZ.
// Flush with RM65-6FB Ø57.0 wrist. Minimum D435 gap 6.40 over full height. Ø8 side pockets, R3 blends, Z=3.8 seat.
// Both finger sets included: 12 prints.
for(x=[-23,23],y=[-26,26]) translate([x,y,0]) color("Silver") {
  drill(0,0,4.2,59.2,4);
  difference(){
    drill(0,0,0.2,4.2,7);
    drill(0,0,0,2.2,3/cos(30),$fn=6);
  }
  difference(){
    rotate([0,0,30]) drill(0,0,55.8,59.0,7/cos(30),$fn=6);
    drill(0,0,55,60,4.1);
  }
}
for(a=[0:60:300]) rotate([0,0,a]) translate([24.5,0,0]) color("Silver"){
  drill(0,0,-6.2,3.8,4);
  difference(){
    drill(0,0,3.8,7.8,7);
    drill(0,0,5.8,8,3/cos(30),$fn=6);
  }
}
module flat_m3(x,y,z,tap){
  translate([x,y,0]) color("Silver") {
    drill(0,0,z-6,tap,2.5);
    drill(0,0,tap,z-1.3,3);
    difference(){
      translate([0,0,z-1.3]) cylinder(h=1.3,d1=3,d2=5.6);
      for(a=[0,90]) rotate([0,0,a]) box(-1.65,1.65,-0.35,0.35,z-0.9,z+1);
    }
  }
}
for(x=[-15.5,15.5],y=[-15.5,15.5]) flat_m3(x,y,62.2,60);
color("WhiteSmoke") import("STL/2_motor_gearbox_body.stl");
// X42S_V2.0B (PLC + RS485) + 42-40, 52 mm bay
module chamfered(r,z,Z){
  a=r-4.5;
  translate([0,0,z]) linear_extrude(height=Z-z)
    polygon([[r,a],[a,r],[-a,r],[-r,a],[-r,-a],[-a,-r],[a,-r],[r,-a]]);
}
color("SeaGreen") chamfered(19.5,9.5,20);
color("FireBrick") {
  box(19.5,23.5,-11.25,11.25,10.5,19.5);
  box(-6.25,6.25,19.5,24,10.5,19.5);
}
color("DimGray") difference(){
  chamfered(21.15,20,60);
  for(x=[-15.5,15.5],y=[-15.5,15.5]) drill(x,y,52,61,2.5);
}
color("Silver") {
  difference(){drill(0,0,60,62,22);drill(0,0,59,63,5.2);}
  rotate([0,0,angle]) difference(){
    drill(0,0,60,60+shaft,5);
    box(2,3,-3,3,60+shaft-18,61+shaft);
  }
}
color("Teal") rotate([0,0,angle]) import("STL/3_pinion_gear_m10_z12.stl");
if(show_cover){
  color("LightSteelBlue") import("STL/5_gearbox_dualrail_cover.stl");
  color("Silver") difference(){drill(0,0,72.9,77.9,11);drill(0,0,72,79,5/cos(180/$fn));}
  // Bottom-up M3x8, flush at Z=60.
  for(x=[-30,30],y=[-53.3,53.3]) translate([x,y,0]) color("Silver") {
    drill(0,0,63,71,3);
    difference(){
      drill(0,0,60,63,5.5);
      drill(0,0,59,61.5,2.5/cos(30),$fn=6);
    }
    difference(){
      drill(0,0,68,70.4,5.5/cos(30),$fn=6);
      drill(0,0,67,71,3.1);
    }
  }
  for(x=[-rail_x,rail_x]) translate([x,0,0]) color("Silver"){
    rail();
    for(y=[-40,40]) translate([0,y,0]){
      drill(0,0,73.5,81.5,3);
      difference(){
        drill(0,0,81.5,84.5,5.5);
        drill(0,0,83,85,2.5/cos(30),$fn=6);
      }
      difference(){
        rotate([0,0,30]) drill(0,0,73.3,75.7,5.5/cos(30),$fn=6);
        drill(0,0,73,76,3.1);
      }
    }
  }
}
for(a=[0,180]) rotate([0,0,a]) translate([0,d,0]){
  color("SteelBlue") import("STL/4_drive_rack_x2.stl");
  if(show_cover){
    translate([rail_x,0,0]) block();
    color("RoyalBlue") import("STL/6_mgn9c_bridge_x2.stl");
    // Single M4x30 cross bolt along local X.
    translate([0,M,99]) rotate([90,0,90]) color("Silver"){
      drill(0,0,-16,14,4);
      difference(){
        drill(0,0,14,18,7);
        drill(0,0,16,19,3/cos(30),$fn=6);
      }
      difference(){
        drill(0,0,-16,-12.8,7/cos(30),$fn=6);
        drill(0,0,-17,-12,4.1);
      }
    }
    for(x=[17,32],y=[B-5,B+5]) flat_m3(x,y,91.8,88.5);
    if(general) color("Gold") import("STL/8_general_finger_straight_x2.stl");
    else color("DarkOrange") import("STL/7_apple_finger_curved_x2.stl");
  }
}
if(show_fruit && !general && gap>=80) color("FireBrick") translate([0,0,138.5]) sphere(d=80);
