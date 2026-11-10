/* 
   PARAMETRISKT SERVOFÄSTE V46 - KRASCHSÄKER OCH REDO FÖR PRINT!
   - FIX 1: ESP-hyllornas fötter går nu hela vägen ner till delningslinjen = ingen svävande plast i locket!
   - FIX 2: Den inre kammaren skärs ut som ett kors. Detta lämnar 4 st 
            massiva hörnstolpar (ca 10x12mm) för skruvarna att bita i.
   - Allt draget internt för en ren design.
*/

$fn = 100; 

// --- VÄLJ VAD SOM SKA RENDERAS ---
// "print"    = Båda delarna platt på byggplattan, redo för export.
// "monterad" = Visar locket fastskruvat på basen.
// "bas"      = Bara huvudkroppen.
// "lock"     = Bara locket (platt).
visa_del = "bas"; 
// Visa kortet (esp32-s3-touch-lcd-1.47.stl, gjord ur esp32.stp) genomskinligt
// i "monterad" för att kontrollera passformen.
visa_kort = true;
// Locket med framsidan mot byggplattan ger en jämn framsida (plattans yta);
// hyllorna i fickans hörn blir då korta överhäng.
lock_fram_ned = true;

// --- PARAMETRAR FÖR ELEKTRONIKBOXEN ---
extra_y = 25;             
esp_pos_y = 82 + extra_y; // ESP32 sitter nu på Y = 107.
pod_top_y = esp_pos_y + 10; // Toppen av modellen är på Y = 117.
lid_split_y = pod_top_y - 12; // Locket delas vid Y = 105 (12 mm tjockt)

// --- 0. TOLERANSER FÖR 3D-UTSKRIFT ---
fit_tol = 0.5;         

// --- 1. MÅTT PÅ METALLPLATTAN ---
plate_dia = 55.0;      
plate_thick = 3.8;     
center_bolt_d = 5.5;   
nut_trap_d = 10.2;     
nut_trap_h = 10.0;     

// --- 2. Z-KALIBRERING ---
block_z = 28; 
pocket_depth = plate_thick; 
plate_center_z = block_z - (pocket_depth / 2);
z_servo_tabs = 17; 

// --- 3. SERVOTS POSITION ---
spline_x = 14;               
servo_pos_x = spline_x - 10; 
servo_pos_y = 42;      

// --- 4. MÅTT PÅ SERVOT ---
servo_body_w = 20.5;     
servo_body_l = 40.5;     
servo_hole_cc = 49.5;    
servo_hole_w_cc = 9.5;   
servo_hole_d = 2.2;      

// --- 5. ESP32 DASHBOARD ---
// Waveshare ESP32-S3-Touch-LCD-1.47, mått ur Waveshares STEP-modell
// (esp32.stp), kontrollmätta: skärmramen 44.5 x 24.55 mm (44.62 med USB-C)
// med 5.75 mm hörnradie. Kortet står på fyra fötter i hörnen: från ramens
// framsida till fötterna 10.3 mm (uppmätt 10.69 inklusive glaset, som sticker
// ut 0.4 mm). Förra kortet, ESP32-S3-LCD-1.47B: 38 x 21, r 0, hylla 7.6.
esp_w = 24.55;         
esp_l = 44.5;          
esp_r = 5.75;          // Hörnradie på kortet; fickan följer den (0 = raka hörn)
esp_landscape = true;  
esp_shelf_depth = 10.3; // Fötterna vilar på hyllan, ramen i jämnhöjd med locket
esp_shelf_rim = 12;     // Hyllans bredd i hörnen sammanlagt (bär fötterna helt)
esp_x = esp_landscape ? esp_l : esp_w;
esp_z = esp_landscape ? esp_w : esp_l;
esp_pod_z = plate_center_z * 2; 

// ----------------------------------------------------
// MATEMATISK PASSFORM FÖR TOPPEN
// ----------------------------------------------------
top_x_left = - (plate_dia + 14) / 2; 
top_x_right = servo_pos_x + (servo_hole_cc + 14) / 2; 
top_w = top_x_right - top_x_left; 
top_cx = top_x_left + (top_w / 2); 


// Rektangel med rundade hörn, centrerad (r = 0 ger raka hörn)
module rounded_rect(w, h, r) {
    if (r <= 0) square([w, h], center=true);
    else offset(r) square([w - 2*r, h - 2*r], center=true);
}

// ==========================================
// --- MODUL FÖR SKRUVHÅL I LOCKET ---
// ==========================================
module lid_screws() {
    screw_x_off = top_w/2 - 4.0; 
    screw_z_off = esp_pod_z/2 - 8.0; 
    
    for(x = [-screw_x_off, screw_x_off]) {
        for(z = [-screw_z_off, screw_z_off]) {
            translate([top_cx + x, pod_top_y + 0.1, esp_pod_z/2 + z])
            rotate([90, 0, 0]) { 
                // Försänkning (Countersink) för M3
                cylinder(d1=6.0, d2=4.2, h=5.0, $fn=30);
                // Frigångshål i det 12mm tjocka locket
                cylinder(d=3.2, h=pod_top_y - lid_split_y + 1, $fn=30);
                // Pilothål ner i basens tjocka hörnstolpar (Djup: 15mm)
                translate([0, 0, pod_top_y - lid_split_y])
                    cylinder(d=2.8, h=15, $fn=30);
            }
        }
    }
}

// ==========================================
// --- HUVUDMODULEN INNAN DELNING ---
// ==========================================
module master_model() {
    difference() {
        // --- ADDITIV GEOMETRI ---
        union() {
            // Nedre delen (rund cykelkoppling och servo)
            linear_extrude(block_z) {
                hull() {
                    circle(d = plate_dia + 14);
                    translate([servo_pos_x, servo_pos_y]) 
                        square([servo_hole_cc + 14, servo_body_w + 14], center=true);
                    translate([top_cx, 65]) 
                        square([top_w, 1], center=true);
                }
            }
            
            // Den fyrkantiga påbyggnaden.
            translate([top_cx, 65 + (pod_top_y - 65)/2, esp_pod_z/2])
                cube([top_w, pod_top_y - 65, esp_pod_z], center=true);
        }

        // --- SUBTRAKTIV GEOMETRI (Cykel och Servo) ---
        translate([0, 0, block_z - pocket_depth]) cylinder(d = plate_dia + fit_tol, h = pocket_depth + 1);
        translate([0, 0, -1]) cylinder(d = center_bolt_d, h = esp_pod_z + 5);
        translate([0, 0, -0.1]) cylinder(d = nut_trap_d, h = nut_trap_h + 0.1, $fn=6);
        translate([0, 0, block_z - pocket_depth]) rotate([0, 0, -45]) translate([15, -25, 0]) cube([50, 50 + fit_tol*2, pocket_depth + 1]);

        translate([50, 15.75 - 50, block_z]) cube([100, 100, pocket_depth * 2], center=true);

        translate([servo_pos_x, servo_pos_y, 4]) cube([servo_body_l + 16, servo_body_w + fit_tol, 10], center=true);
        translate([servo_pos_x, servo_pos_y, z_servo_tabs - 4]) cube([servo_body_l + 2.0, servo_body_w + fit_tol, 8], center=true);
        translate([28.75, servo_pos_y, 11.1]) cube([8, servo_body_w + fit_tol, 4.2], center=true);
        translate([servo_pos_x, servo_pos_y, z_servo_tabs + 10]) cube([servo_hole_cc + 16, servo_body_w + 4 + fit_tol, 20], center=true);
        
        for(x = [-servo_hole_cc/2, servo_hole_cc/2]) {
            for(y = [-servo_hole_w_cc/2, servo_hole_w_cc/2]) {
                translate([servo_pos_x + x, servo_pos_y + y, z_servo_tabs - 15]) cylinder(d = servo_hole_d, h = 16);
            }
        }
        
        translate([spline_x, servo_pos_y, block_z - 0.1]) cylinder(d = 46, h = 50);

        // ==========================================
        // --- ESP32 FICKA & HYLLOR (FIX 1) ---
        // ==========================================
        // A) Övre fickan för skärmen/esp-kroppen (7.6 mm djup), med rundade
        // hörn som följer kortets radie
        translate([top_cx, pod_top_y - esp_shelf_depth/2 + 0.1, plate_center_z])
            rotate([90, 0, 0])
            linear_extrude(esp_shelf_depth + 0.2, center=true)
            rounded_rect(esp_x + fit_tol, esp_z + fit_tol, esp_r + fit_tol/2);
            
        // B) Kors-utskärningen. Startar precis under hyllan och skär 30mm neråt.
        // Detta bygger de 4 hyllpelarna i locket från Z=0 när det ligger på plattan!
        translate([top_cx, pod_top_y - esp_shelf_depth - 15, plate_center_z]) {
            cube([esp_x + fit_tol, 30, esp_z - esp_shelf_rim], center=true);
            cube([esp_x - esp_shelf_rim, 30, esp_z + fit_tol], center=true);
        }

        // ==========================================
        // --- DEN STORA INRE KAMMAREN (FIX 2) ---
        // ==========================================
        cavity_y_start = 66; // Säkerhetszon ovanför servot
        // Slutar vid delningen så att hyllan i locket blir hel (1.7 mm)
        cavity_y_end = min(pod_top_y - esp_shelf_depth - 1, lid_split_y); 
        cavity_y_len = cavity_y_end - cavity_y_start;
        
        // Korsformad kavitet för att lämna MASSIVA hörnstolpar till skruvarna!
        translate([top_cx, cavity_y_start + cavity_y_len/2, esp_pod_z/2]) {
            // Skär brett men lämna 12mm tjockt "tak och golv" (Z-led)
            cube([top_w - 6, cavity_y_len, esp_pod_z - 24], center=true);
            // Skär högt men lämna 10mm tjocka sidoväggar (X-led)
            cube([top_w - 20, cavity_y_len, esp_pod_z - 6], center=true);
        }

        // ==========================================
        // --- TUNNEL FRÅN SERVO TILL KAMMAREN ---
        // ==========================================
        // Enda vägen in/ut: går rakt ner till servot för all kabeldragning
        translate([top_cx, 75, 28])
            rotate([0,90, 0])
            cylinder(d = 12, h = 40);

        // --- SKRUVHÅL FÖR LOCKET ---
        lid_screws();
    }
}

// ==========================================
// --- DELNINGSLOGIK FÖR UTSKRIFT ---
// ==========================================

// Locket platt på byggplattan (Z = 0), framsidan nedåt eller uppåt.
module lid_flat() {
    if (lock_fram_ned)
        translate([0, 0, pod_top_y]) rotate([-90, 0, 0]) lid_part();
    else
        translate([0, 0, -lid_split_y]) rotate([90, 0, 0]) lid_part();
}
module lid_part() {
    intersection() {
        master_model();
        translate([0, lid_split_y + 50, 0])
            cube([200, 100, 200], center=true);
    }
}

if (visa_del == "monterad") {
    master_model();
    // STEP-modellens x (bredd) -> Z, y (längd) -> X, z (framåt) -> Y;
    // fötterna (z = -7.39) står på hyllan.
    if (visa_kort)
        %multmatrix([[0, 1, 0, top_cx], [0, 0, 1, pod_top_y - esp_shelf_depth + 7.39], [1, 0, 0, plate_center_z], [0, 0, 0, 1]])
            import("esp32-s3-touch-lcd-1.47.stl");
} 
else if (visa_del == "print") {
    // 1. BASEN
    difference() {
        master_model();
        translate([0, lid_split_y + 50, 0])
            cube([200, 100, 200], center=true);
    }
    
    // 2. LOCKET (Ligger platt 90mm bort i X-led)
    translate([90, 0, 0]) lid_flat();
}
else if (visa_del == "bas") {
    difference() {
        master_model();
        translate([0, lid_split_y + 50, 0])
            cube([200, 100, 200], center=true);
    }
}
else if (visa_del == "lock") {
    lid_flat();
}