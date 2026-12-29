// V4 DualRail | millimetres | 48 screws | 22 M3 nuts + 8 M4 nuts | 304 stainless
general=false;
gap=general ? 41.6 : 80;
shaft=22.5; // Tip Z=82.5, 4.0 above the flat cover
show_cover=true;
show_fruit=false;
$fn=64;
M=39.5;
rail_x=16.0;
rows=[-60:20:60];
// Stroke 68.0, apple 38.8-106.8, flat 0.4-68.4. 9 x 18.4 keel in 10 mm slot.
// Flat rail seat Z=78.5, split Z=65, pins at (+/-14,+/-69.3).
d=(gap-(general ? 41.6 : 80))/2;
angle=180/14+d/8.75*180/PI;
assert(d>=-20.60001 && d<=13.40001);


module box(x,X,y,Y,z,Z) {translate([x,y,z]) cube([X-x,Y-y,Z-z]);}
module drill(x,y,z,Z,D) {translate([x,y,z]) cylinder(h=Z-z,d=D);}
module rail(){
  difference(){
    box(-4.5,4.5,-70,70,78.5,85);
    for(y=rows){
      drill(0,y,78,86,3.4);
      drill(0,y,81.5,86,6);
    }
  }
}
module block(){
  for(i=[-1,0,1]) color(i==0 ? "SlateGray" : "SeaGreen")
    difference(){
      translate([0,M+i*12.45,0]) rotate([90,0,0])
        linear_extrude(height=i==0 ? 20.9 : 4,center=true)
          polygon([[-10,80.5],[10,80.5],[10,88],[9.5,88.5],[-9.5,88.5],[-10,88]]);
      box(-4.65,4.65,M-21,M+21,80,85.15);
      for(x=[-7.5,7.5],y=[M-5,M+5]) drill(x,y,85.5,89,2.5);
    }
}

color("DarkSlateGray") import("STL/1_rm65_flange_base.stl");
// 4 x M4×55, AF7 nuts in AF7.2 vertical pockets Z=55.8..65
// 57 x 63 base, 57 x 148 deck and cover. Y flare ends at 63. Jaw 8 has a flat 25.6 x 30 mm face with square edges and R5.5 upper corners in XZ.
// Flush with RM65-6FB Ø57.0 wrist. Minimum D435 gap 13.40 over full height. Ø8 side pockets, R3 blends, Z=3.8 seat.
// Both finger sets included: 12 prints, 272.57 cm³.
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
for(x=[-15.5,15.5],y=[-15.5,15.5]) color("Silver"){
  drill(x,y,56,60,2.5);
  drill(x,y,60,62,3);
  difference(){
    drill(x,y,62,65,5.5);
    drill(x,y,63.5,66,2.5/cos(30),$fn=6);
  }
}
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
color("Teal") rotate([0,0,angle]) import("STL/3_pinion_gear_m125_z14.stl");
if(show_cover){
  color("LightSteelBlue") import("STL/5_gearbox_dualrail_cover.stl");
  color("Silver") difference(){drill(0,0,72.9,77.9,11);drill(0,0,72,79,5/cos(180/$fn));}
  // Bottom-up M3x14, tip 0.5 below the rail seat.
  for(x=[-23,23],y=[-69.3,69.3]) translate([x,y,0]) color("Silver") {
    drill(0,0,64,78,3);
    difference(){
      drill(0,0,61,64,5.5);
      drill(0,0,60,62.5,2.5/cos(30),$fn=6);
    }
    difference(){
      drill(0,0,75.4,77.8,5.5/cos(30),$fn=6);
      drill(0,0,75,78,3.1);
    }
  }
  for(x=[-rail_x,rail_x]) translate([x,0,0]) color("Silver"){
    rail();
    for(y=rows) translate([0,y,0]){
      drill(0,0,73.5,81.5,3);
      difference(){
        drill(0,0,81.5,84.5,5.5);
        drill(0,0,83,85,2.5/cos(30),$fn=6);
      }
      difference(){
        rotate([0,0,30]) drill(0,0,73.2,75.7,5.5/cos(30),$fn=6);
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
    // Bottom-entry rack bolts and side-loaded keel nuts.
    for(y=[36,45.6]) translate([0,y,0]) color("Silver"){
      drill(0,0,68.8,82.8,3);
      difference(){
        drill(0,0,65.8,68.8,5.5);
        drill(0,0,65,67.3,2.5/cos(30),$fn=6);
      }
      difference(){
        drill(0,0,78.8,81.2,5.5/cos(30),$fn=6);
        drill(0,0,78,82,3.1);
      }
    }
    // M4x20 cross bolts, axis along local X.
    for(y=[M-5,M+5]) translate([0,y,101]) rotate([90,0,90]) color("Silver"){
      drill(0,0,-12,8,4);
      difference(){
        drill(0,0,8,12,7);
        drill(0,0,10,13,3/cos(30),$fn=6);
      }
      difference(){
        drill(0,0,-12.2,-9,7/cos(30),$fn=6);
        drill(0,0,-13,-8,4.1);
      }
    }
    // MGN9C M3x3, engagement 2.7.
    for(x=[8.5,23.5],y=[M-5,M+5]) color("Silver"){
      drill(x,y,85.8,88.5,2.5);
      drill(x,y,88.5,91.8,3);
      difference(){
        drill(x,y,91.8,94.8,5.5);
        drill(x,y,93.3,95,2.5/cos(30),$fn=6);
      }
    }
    if(general) color("Gold") import("STL/8_general_finger_straight_x2.stl");
    else color("DarkOrange") import("STL/7_apple_finger_curved_x2.stl");
  }
}
if(show_fruit && !general && gap>=80) color("FireBrick") translate([0,0,138.5]) sphere(d=80);
