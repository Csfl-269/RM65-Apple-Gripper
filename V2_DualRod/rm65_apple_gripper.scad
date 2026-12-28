// RM65-6FB 步进电机平行两指苹果夹爪 V2（双 Ø6 镀铬光轴 + LM6UU + 对称居中马鞍版）
// 单位: mm | 坐标系: Z=0 为 RM65-6FB 末端法兰平面，+Z 为夹爪伸出方向
// 结构亮点: 导向与传动彻底分离——夹持力产生的倾覆弯矩与扭转力 100% 由两根跨距 38 mm 的 Ø6 硬化钢光轴承担！
// 适配电机: 淘宝 张大头 Emm42_V5.0 (或 ZDT_X42S) + 42-28 闭环步进一体机 (NEMA 17, 24V, RS485)

$fn = 48;

flange_pcd      = 49.0;   // RM65-6FB 官方分度圆 Ø49 mm (6x M4)
flange_m4_d     = 4.4;
flange_cbore_d  = 8.0;
flange_thick    = 8.0;
mount_x         = 23.0;
mount_y         = 28.0;
nema_bolt       = 31.0;   // NEMA 17 标准 31x31 mm M3
nema_pilot_d    = 22.6;
motor_bay_h     = 42.0;   // 适配 42-23 / 42-28 + Emm42_V5.0 (若用 42-34 改为 48)

gearbox_x       = 56.0;
gearbox_y       = 144.0;  // 内净跨距 132 mm (Y ∈ [-66, +66])
rod_x           = 19.0;   // 双 Ø6 mm 光轴中心距 38 mm
rod_z           = 82.0;   // 光轴中心高度
rod_d           = 6.15;   // Ø6 光轴插孔公差
lm6uu_od        = 12.15;  // LM6UU (6x12x19) 直线轴承外径公差

module rounded_rect(w, l, h, r) {
    linear_extrude(h) offset(r=r) offset(delta=-r) square([w, l], center=true);
}

module part_01_flange_base() {
    difference() {
        rounded_rect(59.0, 68.0, flange_thick, 9.5);
        translate([0, 0, -1]) cylinder(d=16.0, h=flange_thick+2);
        for (a = [0:60:300])
            rotate([0, 0, a]) translate([flange_pcd/2, 0, 0]) {
                translate([0, 0, -1]) cylinder(d=flange_m4_d, h=flange_thick+2);
                translate([0, 0, 3.8]) cylinder(d=flange_cbore_d, h=flange_thick);
            }
        for (sx = [-1, 1], sy = [-1, 1])
            translate([sx*mount_x, sy*mount_y, 0]) {
                translate([0, 0, -1]) cylinder(d=flange_m4_d, h=flange_thick+2);
                translate([0, 0, -0.1]) cylinder(d=flange_cbore_d, h=3.9);
            }
    }
}

color("SlateGray") part_01_flange_base();
