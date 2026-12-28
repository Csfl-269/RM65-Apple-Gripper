// V4 DualRail | millimetres | 40 screws | 12 M3 nuts + 2 M4 nuts
general=false;
gap=general ? 41.4 : 80;
shaft=23; // [22:0.5:24]
show_cover=true;
show_fruit=false;
$fn=64;
M=32;
rail_x=17.5; // Center drive slots and both rack tenons at X=0
d=(gap-(general ? 41.4 : 80))/2;
angle=180/16+d/12*180/PI;
assert(M+d>=11.49999 && M+d<=45.00001);
assert(shaft>=22 && shaft<=24);

module box(x,X,y,Y,z,Z) {translate([x,y,z]) cube([X-x,Y-y,Z-z]);}
module drill(x,y,z,Z,D) {translate([x,y,z]) cylinder(h=Z-z,d=D);}
module rail(){
  difference(){
    box(-4.5,4.5,-60,60,75,81.5);
    for(y=[-50:20:50]){
      drill(0,y,74,82,3.4);
      drill(0,y,78,82,6);
    }
  }
}
module block(){
  for(i=[-1,0,1]) color(i==0 ? "SlateGray" : "SeaGreen")
    difference(){
      translate([0,M+i*12.45,81]) cube([20,i==0 ? 20.9 : 4,8],center=true);
      box(-4.65,4.65,M-21,M+21,76,81.65);
      for(x=[-7.5,7.5],y=[M-5,M+5]) drill(x,y,79,86,2.5);
    }
}

color("DarkSlateGray") import("STL/1_rm65_flange_base.stl");
color("WhiteSmoke") import("STL/2_motor_gearbox_body.stl");
color("SeaGreen") box(-20.5,20.5,-20.5,20.5,10,22);
color("DimGray") box(-21.15,21.15,-21.15,21.15,22,50);
color("Silver") {
  difference(){drill(0,0,50,52,22);drill(0,0,49,53,5.2);}
  rotate([0,0,angle]) difference(){
    drill(0,0,50,50+shaft,5);
    box(2,3,-3,3,49,75);
  }
}
color("Teal") rotate([0,0,angle]) import("STL/3_pinion_gear_m15_z16.stl");
if(show_cover){
  color("LightSteelBlue") import("STL/5_gearbox_dualrail_cover.stl");
  color("Silver") difference(){drill(0,0,68,73,11);drill(0,0,67,74,5/cos(180/$fn));}
  for(x=[-rail_x,rail_x]) translate([x,0,0]) color("Silver") rail();
}
for(a=[0,180]) rotate([0,0,a]) translate([0,d,0]){
  color("SteelBlue") import("STL/4_drive_rack_x2.stl");
  if(show_cover){
    translate([rail_x,0,0]) block();
    color("RoyalBlue") import("STL/6_mgn9c_bridge_x2.stl");
    if(general) color("Gold") import("STL/8_general_finger_straight_x2.stl");
    else color("DarkOrange") import("STL/7_apple_finger_curved_x2.stl");
  }
}
if(show_fruit && !general && gap>=80) color("FireBrick") translate([0,0,138]) sphere(d=80);
