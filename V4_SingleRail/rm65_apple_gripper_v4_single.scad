// V4 SingleRail | millimetres | 30 screws | 4 screw sizes | 12 JLC brass inserts
general=false;
gap=general ? 36.0 : 80;
shaft=10; // Includes pilot. Tip Z=70, roof starts at 70.6
show_cover=true;
show_fruit=false;
$fn=64;
M=32.8;
rows=[-50:20:50];
// Total stroke 59.2 mm. 12 teeth per rack, 8.7 x 10 tenon, 10.1 x 41.6 roof slots.
// Slot and cavity share |X| = 21.10. Side walls 7.40, rack clearance 0.60.
// Local flush faces X = 11.8, 20.5 and Y = 37.8. Pocket X = 11.6..20.7, ear ends at 22.9.
d=(gap-(general ? 36.0 : 80))/2;
angle=180/14+d/8.75*180/PI;
assert(d>=-17.80001 && d<=11.80001);


module box(x,X,y,Y,z,Z) {translate([x,y,z]) cube([X-x,Y-y,Z-z]);}
module drill(x,y,z,Z,D) {translate([x,y,z]) cylinder(h=Z-z,d=D);}
module rail(){
  difference(){
    box(-4.5,4.5,-60,60,74.5,81);
    for(y=rows){
      drill(0,y,74,82,3.4);
      drill(0,y,77.5,82,6);
    }
  }
}
module block(){
  for(i=[-1,0,1]) color(i==0 ? "SlateGray" : "SeaGreen")
    difference(){
      translate([0,M+i*12.45,0]) rotate([90,0,0])
        linear_extrude(height=i==0 ? 20.9 : 4,center=true)
          polygon([[-10,76.5],[10,76.5],[10,84],[9.5,84.5],[-9.5,84.5],[-10,84]]);
      box(-4.65,4.65,M-21,M+21,76,81.15);
      for(x=[-7.5,7.5],y=[M-5,M+5]) drill(x,y,81.5,85,2.5);
    }
}

// Flange to body at (0, ±28.0): Ø3.5 x 2.0 tapered-tip pins, Ø4.0 through holes.
// Both sills at Z=8..10.5: relieved to |Y|=24.5 for |X|<=7.2, leaving 1.5 on each side of the hole.
color("DarkSlateGray") import("STL/1_rm65_flange_base.stl");
// Heat-set sleeves shown at installed pilot diameter, flush at entry.
module insert(z,Z,D) {
  color([0.82,0.65,0.24]) difference(){
    drill(0,0,z,Z,D+0.6);
    drill(0,0,z-1,Z+1,D);
  }
}
for(x=[-23,23],y=[-26,26]) translate([x,y,0]) insert(8,16,4);
// 57 x 63 base, 57 x 126 deck and cover. Two R6 arcs and a common tangent flare from Z=44 to Y=±51 at Z=60.
// Jaw 8 has a flat 21.0 x 30 mm face with square edges and R5.5 upper corners in XZ.
// Flush with RM65-6FB Ø57.0 wrist. Minimum D435 gap 13.40 over full height. Ø8 side pockets, R3 blends, Z=3.8 seat.
// Both finger sets included: 12 prints.
for(x=[-23,23],y=[-26,26]) translate([x,y,0]) color("Silver") {
  drill(0,0,4.2,14.2,4);
  difference(){
    drill(0,0,0.2,4.2,7);
    drill(0,0,0,2.2,3/cos(30),$fn=6);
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
      for(a=[0,90]) rotate([0,0,a]) box(-1.6,1.6,-.35,.35,z-1.2,z+1);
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
    box(2,3,-3,3,60+shaft-7.5,61+shaft);
  }
}
// Pinion hub Z=62.30..70.20. Lower OD 10 stops 0.30 mm above the pilot at rest.
// Round relief Ø5.40 to Z=63.00, then D bore with 7.0 mm nominal shaft engagement.
// Teeth Z=64.80..70.20, upper stop at the cover ceiling Z=70.60.
color("Teal") rotate([0,0,angle]) import("STL/3_pinion_gear_m125_z14.stl");
if(show_cover){
  color("LightSteelBlue") import("STL/5_gearbox_singlerail_cover.stl");
  for(x=[-21.5,21.5],y=[-56.8,56.8]) translate([x,y,0]) insert(64.5,69.5,3);
  for(y=[-50,50]) translate([0,y,0]) insert(69.5,74.5,3);
  // Bottom-up M3x8, flush at Z=60.
  for(x=[-21.5,21.5],y=[-56.8,56.8]) translate([x,y,0]) color("Silver") {
    drill(0,0,63,71,3);
    difference(){
      drill(0,0,60,63,5.5);
      drill(0,0,59,61.5,2.5/cos(30),$fn=6);
    }
  }
  color("Silver"){
    rail();
    for(y=[-50,50]) translate([0,y,0]){
      drill(0,0,69.5,77.5,3);
      difference(){
        drill(0,0,77.5,80.5,5.5);
        drill(0,0,79,81,2.5/cos(30),$fn=6);
      }
    }
  }
}
for(a=[0,180]) rotate([0,0,a]) translate([0,d,0]){
  color("SteelBlue") import("STL/4_drive_rack_x2.stl");
  if(show_cover){
    block();
    color("RoyalBlue") import("STL/6_mgn9c_bridge_x2.stl");
    // Single M4x30 cross bolt along local X.
    translate([0,M,95.2]) rotate([90,0,90]){
      insert(-16.7,-12.7,4);
      color("Silver"){
        drill(0,0,-16.3,13.7,4);
        difference(){
          drill(0,0,13.7,17.7,7);
          drill(0,0,15.7,18,3/cos(30),$fn=6);
        }
      }
    }
    for(x=[-7.5,7.5],y=[M-5,M+5]) flat_m3(x,y,87.8,84.5);
    if(general) color("Gold") import("STL/8_general_finger_straight_x2.stl");
    else color("DarkOrange") import("STL/7_apple_finger_curved_x2.stl");
  }
}
if(show_fruit && !general && gap>=80) color("FireBrick") translate([0,0,134]) sphere(d=80);
