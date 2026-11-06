// --- PARAMETRAR ---

hjul_tjocklek = 10.0;
nippel_diameter = 3.75;
nippel_langd = 6.0;
vajer_diameter = 1.5;

omkrets_botten = 80;
r_sparb = omkrets_botten / (2 * PI);

// --- TOLERANSER ---
vajer_spelvidd = 2.8; 
nippel_tol = 0.6;     
servo_tol = 0.2;      

// --- SKRUV-PARAMETRAR ---
skruvhal_diameter = 3.2;       // Hålet för själva skruven (Breddat)
skruvhuvud_diameter = 6.5;     // Bredd på hålet för skruvskallen
skruvhuvud_djup = 3.0;         // Hur djupt ner i hjulet skruvskallen försänks

// Radien för U-spårets mitt
wire_center_r = r_sparb + vajer_spelvidd/2;
hjul_radie = wire_center_r + 4.0; 

// Servots axeldjup
servo_axel_djup = 5.0;

$fn = 100;

// --- HUVUDMODUL ---
module vajerhjul() {
    difference() {
        cylinder(h = hjul_tjocklek, r = hjul_radie, center = true);
        
        // 1. U-spår
        rotate_extrude() {
            translate([wire_center_r, 0, 0]) {
                circle(d = vajer_spelvidd, $fn = 30);
                translate([(hjul_radie - wire_center_r)/2 + 0.1, 0, 0])
                    square([hjul_radie - wire_center_r + 0.2, vajer_spelvidd], center = true);
            }
        }
        
        // 2. L-låset
        translate([wire_center_r, 0, 0]) {
            las_utskarning();
        }

        // 3. Servofäste (25T Spline) i botten (-Z)
        translate([0, 0, -hjul_tjocklek/2 - 0.1])
            servo_25t_spline(servo_axel_djup + 0.1);
            
        // 4. Fasning (Tratt) för servot
        translate([0, 0, -hjul_tjocklek/2 - 0.1])
            cylinder(h = 1.2, d1 = 7.0, d2 = 6.1, $fn = 60);
            
        // 5. Hål för fästskruv (genomgående)
        cylinder(h = hjul_tjocklek + 2, d = skruvhal_diameter, center = true);
        
        // 6. Försänkning för skruvskallen (från toppen och ner)
        translate([0, 0, hjul_tjocklek/2 - skruvhuvud_djup])
            cylinder(h = skruvhuvud_djup + 1, d = skruvhuvud_diameter, center = false);
    }
}

// --- MODUL FÖR L-LÅS ---
module las_utskarning() {
    nd = nippel_diameter + nippel_tol; 
    nl = nippel_langd + nippel_tol;    
    
    // A) Fickan (Viloplatsen)
    cylinder(h = nl, d = nd, center = true);
        
    // B) Den interna glidtunneln
    translate([0, 3.75, 0])
        cube([nd, 7.5, nl + 0.4], center = true);
        
    // C) Ingångsfönstret 
    translate([(hjul_radie - wire_center_r)/2, 7.5, 0])
        cube([hjul_radie - wire_center_r + 0.5, nd + 2.0, nl + 1.5], center = true);
        
    // D) Snap-fit haken 
    translate([nd/2 - 0.1, 3.75, 0])
        cylinder(h = nl + 1, d = 1.0, center = true, $fn=20);
}

// --- MODUL FÖR 25T SPLINE ---
module servo_25t_spline(djup) {
    r_yttre = (5.92 + servo_tol) / 2; 
    r_inre = (5.5 + servo_tol) / 2;  

    linear_extrude(height = djup) {
        difference() {
            circle(r = r_yttre, $fn = 60);
            for(i = [0 : 24]) {
                rotate([0, 0, i * (360 / 25)])
                    translate([r_yttre, 0, 0])
                        circle(r = r_yttre - r_inre, $fn = 15);
            }
        }
    }
}

vajerhjul();