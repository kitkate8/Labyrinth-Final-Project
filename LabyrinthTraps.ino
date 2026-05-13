
#include <LedControl.h>

int DIN = 11;
int CS = 10;
int CLK = 13;
LedControl lc=LedControl(DIN, CLK, CS,0);

int i_start = 6; // sets the intial player position
int j_start = 6;

int i_new = 0;
int j_new = 0;
int level = 1;
int i = i_start;
int j = j_start;

int walls1[8][8] = {
  {1, 1, 1, 1, 0, 1, 0, 1},
  {0, 0, 0, 0, 0, 0, 0, 1}, 
  {1, 1, 1, 1, 0, 1, 0, 1}, 
  {1, 0, 0, 1, 0, 1, 1, 1}, 
  {1, 0, 1, 1, 0, 0, 0, 0},
  {0, 0, 0, 0, 0, 1, 1, 1},
  {1, 0, 1, 1, 0, 0, 0, 1}, //remeber to reconstruct
  {1, 1, 1, 1, 1, 1, 1, 1}
};

int walls3[8][8] = {
  {1, 1, 1, 0, 0, 0, 0, 1},
  {1, 0, 0, 0, 1, 1, 0, 0},
  {1, 1, 0, 0, 0, 0, 0, 0},
  {1, 0, 0, 0, 1, 1, 1, 1},
  {1, 0, 1, 0, 0, 0, 0, 1},
  {1, 0, 1, 1, 1, 1, 1, 1},
  {0, 0, 0, 0, 0, 0, 0, 1},
  {1, 0, 1, 1, 1, 1, 1, 1},
};

#include <Wire.h>
#include <SPI.h>
#include <SparkFunLSM9DS1.h>
LSM9DS1 imu;

#define PRINT_CALCULATED
#define PRINT_SPEED 50 // 150 ms between prints
static unsigned long lastPrint = 0; // Keep track of print time
#define DECLINATION -8.58 // Declination (degrees) in Boulder, CO.

void printGyro();
void printAccel();
void printMag();
void printAttitude(float ax, float ay, float az, float mx, float my, float mz);

void setup() {

  lc.shutdown(0,false);
  lc.setIntensity(0,0);
  lc.clearDisplay(0);

  Serial.begin(115200);

  Wire.begin();

  if (imu.begin() == false) // with no arguments, this uses default addresses (AG:0x6B, M:0x1E) and i2c port (Wire).
  {
    Serial.println("Failed to communicate with LSM9DS1.");
    Serial.println("Double-check wiring.");
    Serial.println("Default settings in this sketch will " \
                   "work for an out of the box LSM9DS1 " \
                   "Breakout, but may need to be modified " \
                   "if the board jumpers are.");
    while (1);
  }
}
void maze1() { //initializes the first maze
  lc.setColumn(0, 0, B11111111);
  lc.setColumn(0, 1, B00000001);
  lc.setColumn(0, 2, B11110101);
  lc.setColumn(0, 3, B10010111);
  lc.setColumn(0, 4, B10110000);
  lc.setColumn(0, 5, B00000111);
  lc.setColumn(0, 6, B10110001);
  lc.setColumn(0, 7, B11111111);
}

void maze3 (){
  lc.setColumn(0, 0, B11100001);
  lc.setColumn(0, 1, B10001101);
  lc.setColumn(0, 2, B11000000);
  lc.setColumn(0, 3, B10001111);
  lc.setColumn(0, 4, B10100001);
  lc.setColumn(0, 5, B10111111);
  lc.setColumn(0, 6, B00000001);
  lc.setColumn(0, 7, B10111111);
}
void level2(){
  lc.setColumn(0, 0, B00000000);
  lc.setColumn(0, 1, B10000010);
  lc.setColumn(0, 2, B10000010);
  lc.setColumn(0, 3, B10000010);
  lc.setColumn(0, 4, B10101010);
  lc.setColumn(0, 5, B10101010);
  lc.setColumn(0, 6, B10010010);
  lc.setColumn(0, 7, B00000000);
  delay(750);

  lc.setColumn(0, 0, B00000000);
  lc.setColumn(0, 1, B01111100);
  lc.setColumn(0, 2, B01000100);
  lc.setColumn(0, 3, B0110000);
  lc.setColumn(0, 4, B00110000);
  lc.setColumn(0, 5, B00011000);
  lc.setColumn(0, 6, B00001100);
  lc.setColumn(0, 7, B01111110);
  delay(750);
}
void win() {
  lc.setRow(0, 0, B00000000); // U
  lc.setRow(0, 1, B01111100);
  lc.setRow(0, 2, B00000110);
  lc.setRow(0, 3, B00000010);
  lc.setRow(0, 4, B00000010);
  lc.setRow(0, 5, B00000110);
  lc.setRow(0, 6, B01111100);
  lc.setRow(0, 7, B00000000);
  delay(750);

  lc.setRow(0, 0, B01111100); //W
  lc.setRow(0, 1, B00000010);
  lc.setRow(0, 2, B00000100);
  lc.setRow(0, 3, B00001000);
  lc.setRow(0, 4, B00000100);
  lc.setRow(0, 5, B00000010);
  lc.setRow(0, 6, B01111100);
  lc.setRow(0, 7, B00000000);
  delay(750);

  lc.setRow(0, 0, B00000000); //I
  lc.setRow(0, 1, B00000000);
  lc.setRow(0, 2, B01000010);
  lc.setRow(0, 3, B01111110);
  lc.setRow(0, 4, B01000010);
  lc.setRow(0, 5, B00000000);
  lc.setRow(0, 6, B00000000);
  lc.setRow(0, 7, B00000000);
  delay(750);

  lc.setRow(0, 0, B00000000); //N
  lc.setRow(0, 1, B01111110);
  lc.setRow(0, 2, B00000100);
  lc.setRow(0, 3, B00001000);
  lc.setRow(0, 4, B00010000);
  lc.setRow(0, 5, B00100000);
  lc.setRow(0, 6, B01111110);
  lc.setRow(0, 7, B00000000);
  delay(750);

  lc.setRow(0, 0, B00000000); //smiley face :)
  lc.setRow(0, 1, B00000100);
  lc.setRow(0, 2, B01100110);
  lc.setRow(0, 3, B00000010);
  lc.setRow(0, 4, B00000010);
  lc.setRow(0, 5, B01100110);
  lc.setRow(0, 6, B00000100);
  lc.setRow(0, 7, B00000000);
  delay(5000);
  while(true); // keeps the smiley face running 
}
void oopsie() {
  lc.setRow(0, 0, B00000000); //sad face :(
  lc.setRow(0, 1, B00000010);
  lc.setRow(0, 2, B01100100);
  lc.setRow(0, 3, B00000100);
  lc.setRow(0, 4, B00000100);
  lc.setRow(0, 5, B01100100);
  lc.setRow(0, 6, B00000010);
  lc.setRow(0, 7, B00000000);
  delay(500);
}
void player() { //controls the player movement

  if (imu.calcAccel(imu.ax) < -0.1){ //move left
   i_new = i + 1;
  }
  if (imu.calcAccel(imu.ax) > 0.1){ //move right
    i_new = i - 1;
  }
  if (-0.1 < imu.calcAccel(imu.ax) && imu.calcAccel(imu.ax) < 0.1){ //dont move
    i_new = i;
  }
  if (imu.calcAccel(imu.ay) < -0.1){ //move up
    j_new = j - 1;
  }
  if (imu.calcAccel(imu.ay) > 0.1){ //move down
    j_new = j + 1;
  }
  if (-0.1 < imu.calcAccel(imu.ay) && imu.calcAccel(imu.ay) < 0.1){ //dont move
    j_new = j;
  }
  if (level == 1){
    maze1();
    lc.setLed(0, i, j, true);
    if (walls1[j_new][i_new] == 0){
    lc.setLed(0, i_new, j_new, true);
    lc.setLed(0, i, j, false);
    i = i_new;
    j = j_new;
    }
    if (i_new == 6 && j_new == 0){
    i = i_start;
    j = j_start;
    i_new = i_start;
    j_new = j_start;
    delay(50);
    level2();
    level = 2;
   }
  }

  if (level == 2){
    maze3();
    lc.setLed(0, i, j, true);
    if (walls3[j_new][i_new] == 0){
      lc.setLed(0, i_new, j_new, true);
      lc.setLed(0, i, j, false);
      i = i_new;
      j = j_new;
    }
    if (i_new == 7 && j_new == 2){
    win();
   }
  }

  if (i_new < 0 || i_new > 7 || j_new < 0 || j_new > 7) { //resets if player falls off
    level = 1;
    i = 6;
    j = 6;
    oopsie();

  }
  delay(PRINT_SPEED);
}


void loop() {

  if ( imu.accelAvailable() )
  {
    // To read from the accelerometer, first call the
    // readAccel() function. When it exits, it'll update the
    // ax, ay, and az variables with the most current data.
    imu.readAccel();
  }

  if ((lastPrint + PRINT_SPEED) < millis())
  {
    printAccel(); // Print "A: ax, ay, az"
    // Print the heading and orientation for fun!
    // Call print attitude. The LSM9DS1's mag x and y
    // axes are opposite to the accelerometer, so my, mx are
    // substituted for each other.
   printAttitude(imu.ax, imu.ay, imu.az,
                  -imu.my, -imu.mx, imu.mz);
                    
    Serial.println();

    lastPrint = millis(); // Update lastPrint time
  }
  player();
  if (level == 1){
  lc.setLed(0, 6, 0, false);
  delay(200);
  lc.setLed(0, 6, 0, true);
  delay(200);
  }
  if (level == 2){
    lc.setLed(0, 7, 2, false);
    delay(200);
    lc.setLed(0, 7, 2, true);
    delay(200);
  }
}

void printAccel()
{
  // Now we can use the ax, ay, and az variables as we please.
  // Either print them as raw ADC values, or calculated in g's.
  Serial.print("A: ");
#ifdef PRINT_CALCULATED
  // If you want to print calculated values, you can use the
  // calcAccel helper function to convert a raw ADC value to
  // g's. Give the function the value that you want to convert.
  Serial.print(imu.calcAccel(imu.ax), 2);
  Serial.print(", ");
  Serial.print(imu.calcAccel(imu.ay), 2);
  Serial.print(", ");
  Serial.print(imu.calcAccel(imu.az), 2);
  Serial.println(" g");
#endif
}

void printAttitude(float ax, float ay, float az, float mx, float my, float mz){}