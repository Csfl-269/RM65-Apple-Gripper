// V3-A | mm | keep STL/ beside this file. M3: 4 motor + 6 rail + 8 blocks.
// M4: 6 flange + 4 body + 2 cross bolts (35 mm) + 2 nuts. 30 screws total.
general=false;
gap=general ? 41.4 : 80;
shaft=23; // [22:0.5:24]
show_cover=true;
show_fruit=false;
$fn=64;
M=41.5;
d=(gap-(general ? 41.4 : 80))/2;
angle=180/16+d/12*180/PI;
assert(M+d>=20.99999 && M+d<=54.50001);
assert(shaft>=22 && shaft<=24);

module box(x,X,y,Y,z,Z) {translate([x,y,z]) cube([X-x,Y-y,Z-z]);}
module drill(x,y,z,Z,D) {translate([x,y,z]) cylinder(h=Z-z,d=D);}
module rail(){
  difference(){
    box(-4.5,4.5,-75,75,75,81.5);
    for(y=[-60:20:60]){
      drill(0,y,74,82,3.4);
      drill(0,y,78,82,6);
    }
  }
}
module block(){
  for(i=[-1,0,1]) color(i==0 ? "SlateGray" : "SeaGreen")
    difference(){
      translate([0,M+i*17.45,81]) cube([20,i==0 ? 29.9 : 5,8],center=true);
      box(-4.65,4.65,M-21,M+21,76,81.65);
      for(x=[-7.5,7.5],y=[M-8,M+8]) drill(x,y,79,86,2.5);
    }
}

color("DarkSlateGray") import("STL/01_rm65_flange_base.stl");
color("WhiteSmoke") import("STL/02_motor_gearbox_body.stl");
color("SeaGreen") box(-20.5,20.5,-20.5,20.5,10,22);
color("DimGray") box(-21.15,21.15,-21.15,21.15,22,50);
color("Silver") {
  difference(){drill(0,0,50,52,22);drill(0,0,49,53,5.2);}
  rotate([0,0,angle]) difference(){
    drill(0,0,50,50+shaft,5);
    box(2,3,-3,3,49,75);
  }
}
color("Teal") rotate([0,0,angle]) import("STL/04_pinion_gear_m15_z16.stl");
if(show_cover){
  color("LightSteelBlue") import("STL/03_gearbox_mgn9_cover.stl");
  color("Silver") difference(){drill(0,0,68,73,11);drill(0,0,67,74,5);}
  color("Silver") rail();
}
for(a=[0,180]) rotate([0,0,a]) translate([0,d,0]){
  color("SteelBlue") import("STL/05_drive_rack_x2.stl");
  if(show_cover){
    block();
    color("RoyalBlue") import("STL/06_mgn9h_bridge_x2.stl");
    if(general) color("Gold") import("STL/07b_general_finger_straight_x2.stl");
    else color("DarkOrange") import("STL/07a_apple_finger_curved_x2.stl");
  }
}
if(show_fruit && !general && gap>=80) color("FireBrick") translate([0,0,128]) sphere(d=80);
