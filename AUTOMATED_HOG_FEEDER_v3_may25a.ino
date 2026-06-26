
/* CLOUD VARIABLES
bool feedLevelCriticalPreStarter;
bool feedLevelCriticalStarter;
bool feedLevelCriticalGrower;
bool feedLevelCriticalFinisher;
bool waterLevelCritical;

string criticalFeedType

String feedNowFeedPreference;
String feedNowFeedType;
String feedNowPen;
String feedNowResponse;
String feedNowSetup;
int feedNowFeedsAmount;
float feedNowWaterAmount;
bool feedNowButton;

String instance1FeedPreference;
String instance1FeedType;
int instance1FeedGrams;
float instance1WaterML;
float instance1WaterSetup;
CloudTime instance1Time;
bool instance1StatusLed;

String instance2FeedPreference;
String instance2FeedType;
int instance2FeedGrams;
float instance2WaterML;
float instance2WaterSetup;
float instance3WaterML;
CloudTime instance2Time;
bool instance2StatusLed;

String instance3FeedPreference;
String instance3FeedType;
int instance3FeedGrams;
float instance3WaterSetup;
CloudTime instance3Time;
bool instance3StatusLed;

String instance4FeedPreference;
String instance4FeedType;
int instance4FeedGrams;
float instance4WaterML;
float instance4WaterSetup;
CloudTime instance4Time;
bool instance4StatusLed;

String instance5FeedPreference;
String instance5FeedType;
int instance5FeedGrams;
float instance5WaterML;
float instance5WaterSetup;
CloudTime instance5Time;
bool instance5StatusLed;

String instance6FeedPreference;
String instance6FeedType;
int instance6FeedGrams;
float instance6WaterML;
float instance6WaterSetup;
CloudTime instance6Time;
bool instance6StatusLed;

String instance7FeedPreference;
String instance7FeedType;
int instance7FeedGrams;
float instance7WaterML;
float instance7WaterSetup;
CloudTime instance7Time;
bool instance7StatusLed;

String instance8FeedPreference;
String instance8FeedType;
int instance8FeedGrams;
float instance8WaterML;
float instance8WaterSetup;
CloudTime instance8Time;
bool instance8StatusLed;

float finisherLevel;
float growerLevel;
float preStarterLevel;
float starterLevel;
float waterLevel;

bool usePen1;
bool usePen2;

CloudTime hogBirthDatePen1;
CloudTime hogBirthDatePen2;

*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <RTClib.h>
#include "thingProperties.h"

// RTC module parameters
#define RTC_I2C_ADDRESS 0x68

// Servo parameters
#define SERVOMIN  70 // Minimum pulse length
#define SERVOMAX  600 // Maximum pulse length
#define SERVO_FREQ 50 // Analog servos run at ~50 Hz

#define NUM_SENSORS 5 // Number of Sensors

// Ultrasonic sensor pin definitions
const int triggerPins[NUM_SENSORS] = {32, 33, 25,26,27};
const int echoPins[NUM_SENSORS] = {36, 39, 34,35,14};
float distance[NUM_SENSORS];

// Relay Pin Definitions
#define NUM_RELAYS 4 // Number of Relays
const int relayPin[NUM_RELAYS]={12,13,15,4};

#define relayBootLoader 16

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
RTC_DS3231 rtc;

// Feed-to-Water Ratios (mL water per 100g feed)  
const float PRE_STARTER_WATER_RATIO = 3.5; // 350 mL water : 100 g feed
const float STARTER_WATER_RATIO = 3.0;    // 300 mL water : 100 g feed
const float GROWER_WATER_RATIO = 2.5;     // 250 mL water : 100 g feed
const float FINISHER_WATER_RATIO = 2.0;   // 200 mL water : 100 g feed

// Maximum Daily Consumption Rates (kg/day)
const float MAX_CONSUMPTION_PRE_STARTER = 0.8; // Pre-Starter
const float MAX_CONSUMPTION_STARTER = 1.0;     // Starter
const float MAX_CONSUMPTION_GROWER = 1.5;      // Grower
const float MAX_CONSUMPTION_FINISHER = 2.0;    // Finisher

// Constants for feed storage
const float MAX_DISTANCE_CM = 33.0; // Max distance when the tank is empty
const float MIN_DISTANCE_CM = 5.0; // Min distance when the tank is full
const float MAX_FEED_KG = 10.0;     // Max feed weight in kilograms
const float FEED_CONSUMPTION_RATE[NUM_SENSORS-1] = {0.8, 1.0, 1.5, 2.0}; // Consumption rate in kg/day for each feed type

// Define a struct to store feeding details
struct FeedingInstance 
{
  String feedType;      // Type of feed
  String preference;    // Wet or Dry
  int feedGrams;        // Feed amount in grams
  float waterMl;          // Water amount in ml (only for wet feeding)
  int scheduleHour;     // Feeding hour
  int scheduleMinute;   // Feeding minute
  int scheduleSeconds;  // Feeding seconds
};
const int MAX_FEEDING_INSTANCES = 8;
FeedingInstance feedingInstances[MAX_FEEDING_INSTANCES];

struct BirthDate
{
  int birthYear;
  int birthMonth;
  int birthDay;
};
BirthDate hogBirthDate[2]= {{0, 0, 0}, {0, 0, 0}};

float feedWeight[4];
float daysRemaining[4];

String feedPen1;
String feedPen2;
float waterLevelSys;

unsigned long lastDebugTime = 0;
const long debugInterval = 6000; // Print debug info 

int lastResetDay = -1;  // Track the last day we reset the instances

void setup() 
{
  setCpuFrequencyMhz(80);
  
  pinMode(relayBootLoader,OUTPUT);
  digitalWrite(relayBootLoader,LOW);
  delay(2000);
  Serial.begin(115200);
  delay(1500); 

  initProperties();

  // Connect to Arduino IoT Cloud
  ArduinoCloud.begin(ArduinoIoTPreferredConnection);
  
  setDebugMessageLevel(2);
  ArduinoCloud.printDebugInfo();

  Wire.begin(); // Default SDA and SCL pins (ESP32: GPIO21 and GPIO22)
  Wire.setClock(400000);

  // Initialize RTC
  Wire.beginTransmission(RTC_I2C_ADDRESS);
  if (Wire.endTransmission() != 0) 
  {
    Serial.println("Could not find RTC module at address 0x68!");
    while (1){}
  } 
  else 
  {
    Serial.println("RTC module detected at address 0x68!");
  }
  if (!rtc.begin()) 
  {
    Serial.println("Couldn't initialize RTC library!");
    while (1){}
  }
  // DateTime currentTime(2025, 5, 20, 0, 31, 30);  // Year, Month, Day, Hour, Minute, Second
  // rtc.adjust(currentTime);
  
  if (rtc.lostPower()) 
  {
    Serial.println("RTC lost power, setting the time!");
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  // Initialize PCA9685 module for servos
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10); 
  
  for(int servos=0;servos<8;servos++)
  {
    // if(servos>=0&&servos<4)
    // {
    //   //Close Pens First
    //   for (int angle = 90; angle <= 180; angle +=30 ) 
    //   {
    //     setServoAngle(servos, angle); // Channel 5, angle
    //      delay(50); // Wait for the servo to reach the position        
    //   } 
      
    //   delay(500);
    // }

    if(servos>=4&&servos<8)
    {
      //Close Pens First
      for (int angle = 0; angle <= 180; angle += 30) 
      {
        setServoAngle(servos, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(500);
    }
  }

  delay(5000);
  digitalWrite(relayBootLoader,HIGH);
  
  // Initialize ultrasonic pins
  for (int i = 0; i < NUM_SENSORS; i++) 
  {
    pinMode(triggerPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);
  }

  //Initialize relay pins
  for(int relays=0;relays<NUM_RELAYS;relays++)
  {
    pinMode(relayPin[relays], OUTPUT);
    digitalWrite(relayPin[relays],HIGH);
  }

  delay(1000);

  // Initialize status LEDs
  instance1StatusLed = false;
  instance2StatusLed = false;
  instance3StatusLed = false;
  instance4StatusLed = false;
  instance5StatusLed = false;
  instance6StatusLed = false;
  instance7StatusLed = false;
  instance8StatusLed = false;

  // Initialize feed now variables
  feedNowFeedPreference = "";
  feedNowFeedType = "";
  feedNowPen = "";
  feedNowResponse = "";
  feedNowSetup = "";
  feedNowFeedsAmount = 0;
  feedNowWaterAmount = 0.0;
  feedNowButton = false;

}

void loop() 
{
  ArduinoCloud.update();

  digitalWrite(relayBootLoader,HIGH);
  unsigned long previousMillis = 0; 
  const long interval = 1000;
  unsigned long currentMillis = millis();
  DateTime now = rtc.now();

  // Check if it's a new day and reset instances if needed
  if (now.day() != lastResetDay) 
  {
    // Only re-enable instances that are properly configured
    // Check each instance's configuration before enabling
    if (instance1FeedType.length() > 0 && instance1FeedGrams > 0 && instance1Time > 0) {
      instance1StatusLed = true;
    }
    if (instance2FeedType.length() > 0 && instance2FeedGrams > 0 && instance2Time > 0) {
      instance2StatusLed = true;
    }
    if (instance3FeedType.length() > 0 && instance3FeedGrams > 0 && instance3Time > 0) {
      instance3StatusLed = true;
    }
    if (instance4FeedType.length() > 0 && instance4FeedGrams > 0 && instance4Time > 0) {
      instance4StatusLed = true;
    }
    if (instance5FeedType.length() > 0 && instance5FeedGrams > 0 && instance5Time > 0) {
      instance5StatusLed = true;
    }
    if (instance6FeedType.length() > 0 && instance6FeedGrams > 0 && instance6Time > 0) {
      instance6StatusLed = true;
    }
    if (instance7FeedType.length() > 0 && instance7FeedGrams > 0 && instance7Time > 0) {
      instance7StatusLed = true;
    }
    if (instance8FeedType.length() > 0 && instance8FeedGrams > 0 && instance8Time > 0) {
      instance8StatusLed = true;
    }
    lastResetDay = now.day();
    ArduinoCloud.update();
  }
  
  if (currentMillis - previousMillis >= interval) 
  {
    previousMillis = currentMillis;
    for (int i = 0; i < NUM_SENSORS; i++) 
    {
      // Read ultrasonic sensors
      digitalWrite(triggerPins[i], LOW);
      delayMicroseconds(2);
      digitalWrite(triggerPins[i], HIGH);
      delayMicroseconds(10);
      digitalWrite(triggerPins[i], LOW);
      delayMicroseconds(2);
      long duration = pulseIn(echoPins[i], HIGH);
      distance[i] = duration * 0.0343 / 2;
    }

    calculateFeedLevels();
    checkFeedLevels();
    calculateWaterLevel();
    updateBirthDates();
    
    feedPen1 = calculateHogAgeAndRecommendFeed(1);
    feedPen2 = calculateHogAgeAndRecommendFeed(2);
    
    // Update water recommendations for all instances
    for(int j = 1; j <= 8; j++) 
    {
      autoReccomendWater(j);
    }

     // First handle Pen 1 (instances 1-4)
    for (int i = 0; i < 4; i++) // Check Pen 1 instances (0-3)
    {  
      // Check if this is a valid feeding instance using status LED
      bool isInstanceValid = false;
      switch(i) 
      {
        case 0: isInstanceValid = instance1StatusLed; break;
        case 1: isInstanceValid = instance2StatusLed; break;
        case 2: isInstanceValid = instance3StatusLed; break;
        case 3: isInstanceValid = instance4StatusLed; break;
      }
        
      if (isInstanceValid) 
      {
        // Check if it's time to feed (within the last minute)
        if (now.hour() == feedingInstances[i].scheduleHour &&
            now.minute() == feedingInstances[i].scheduleMinute &&
            now.second() < 60) // Allow any second in the minute
        {   
          // Check if this instance hasn't been fed in the last 2 minutes
          static unsigned long lastFeedTime[4] = {0, 0, 0, 0};  // Track last feed time for each instance
          unsigned long currentTime = now.unixtime();
                
          if (currentTime - lastFeedTime[i] >= 120) // 120 seconds = 2 minutes
          {  
            // Check if Pen 1 is ready for feeding
            if (isPenReady(1)) 
            {
              lastFeedTime[i] = currentTime;  // Update last feed time

              //Close Pens First
              for (int angle = 90; angle <= 180; angle += 30) 
              {
                setServoAngle(5, angle); // Channel 5, angle
                delay(50); // Wait for the servo to reach the position        
              }
              delay(1000);
              for (int angle = 90; angle <= 180; angle += 30) 
              {
                setServoAngle(6, angle); // Channel 5, angle
                delay(50); // Wait for the servo to reach the position        
              }
              delay(1000); // Wait for 1 second
              // Dispense feed
              dispenseFeed(feedingInstances[i].feedType, feedingInstances[i].feedGrams); 

              //Start Mixer
              digitalWrite(relayPin[1],LOW);
      
              // Dispense water if wet feeding
              if (feedingInstances[i].preference == "Wet" && feedingInstances[i].waterMl > 0) 
              {
                dispenseWater(feedingInstances[i].waterMl);
              }
              
              smartDelay(30);

              //Open pen 1      
              for (int angle = 180; angle >= 90; angle -= 30) 
              {
                setServoAngle(5, angle); // Channel 4, angle
                 delay(50); // Wait for the servo to reach the position        
              } 

              smartDelay(30);

              if (feedingInstances[i].preference == "Wet")
              {
                //Open pen 1 Cleaning angle      
                for (int angle = 180; angle >= 0; angle -= 30) 
                {
                  setServoAngle(4, angle); // Channel 6, angle
                 delay(50); // Wait for the servo to reach the position        
                } 
                delay(1000);
        
                dispenseWater(150);
  
                smartDelay(30);
  
                //Close Pen 1 Cleaning Back
                for (int angle = 0; angle <= 180; angle += 30) 
                {
                  setServoAngle(4, angle); // Channel 6, angle
                  delay(50); // Wait for the servo to reach the position        
                }
              }

              //Turn Off Mixer
              digitalWrite(relayPin[1],HIGH);

              //Close Pen Back
              for (int angle = 90; angle <= 180; angle += 30) 
              {
                setServoAngle(5, angle); // Channel 5, angle
                delay(50); // Wait for the servo to reach the position        
              }
              delay(1000);
            }
          }
        }
      }
    }

    // Then handle Pen 2 (instances 5-8)
    for (int i = 4; i < 8; i++) // Check Pen 2 instances (4-7)
    {  
      // Skip all Pen 2 checks if a feeding is already in progress
      static bool pen2FeedingInProgress = false; // Keep this line
      static unsigned long pen2FeedingEndTime = 0; // Keep this line
      
      if (pen2FeedingInProgress && millis() > pen2FeedingEndTime) 
      {
        pen2FeedingInProgress = false; // Reset flag after timeout
      }
      
      if (pen2FeedingInProgress) 
      {
        break; // Skip all other instances if already feeding
      }
      
      // Check if this is a valid feeding instance using status LED
      bool isInstanceValid = false;
      switch(i) 
      {
        case 4: isInstanceValid = instance5StatusLed; break;
        case 5: isInstanceValid = instance6StatusLed; break;
        case 6: isInstanceValid = instance7StatusLed; break;
        case 7: isInstanceValid = instance8StatusLed; break;
      }
        
      if (isInstanceValid) 
      {
        // Use exact time match like in Pen 1 (not a time window)
        if (now.hour() == feedingInstances[i].scheduleHour && 
            now.minute() == feedingInstances[i].scheduleMinute &&
            now.second() < 60) 
        {
          // Check if Pen 2 is ready for feeding
          if (isPenReady(2)) 
          {
            // Set feeding in progress flag with 3-minute timeout
            pen2FeedingInProgress = true;
            pen2FeedingEndTime = millis() + 180000; // 3 minutes = 180000 ms
            
            //Close Pens First
            for (int angle = 90; angle <= 180; angle += 30) 
            {
              setServoAngle(5, angle); // Channel 5, angle
              delay(50); // Wait for the servo to reach the position        
            }
            delay(1000);
            for (int angle = 90; angle <= 180; angle += 30) 
            {
              setServoAngle(6, angle); // Channel 5, angle
              delay(50); // Wait for the servo to reach the position        
            }
            delay(1000); // Wait for 1 second
            
            // Dispense feed
            dispenseFeed(feedingInstances[i].feedType, feedingInstances[i].feedGrams);
            
            //Start Mixer
            digitalWrite(relayPin[1],LOW);
              
            // Dispense water if wet feeding
            if (feedingInstances[i].preference == "Wet" && feedingInstances[i].waterMl > 0) 
            {
              dispenseWater(feedingInstances[i].waterMl);
            }

            //Brewing time
            smartDelay(30);
            
            //Open pen 2      
            for (int angle = 180; angle >= 90; angle -= 30) 
            {
              setServoAngle(6, angle);
              delay(50);
            } 
            
            smartDelay(30);

            //Cleans if Wet
            if (feedingInstances[i].preference == "Wet")
            {
              //Open pen 2 cleaning angle     
              for (int angle = 180; angle >= 0; angle -= 30) 
              {
              setServoAngle(7, angle); // Channel 5, angle
              delay(50); // Wait for the servo to reach the position        
              } 
              delay(1000);
            
              dispenseWater(150);
            
              smartDelay(30);
      
              //Close Pen 2 cleaning angle Back
              for (int angle = 0; angle <= 180; angle += 20) 
              {
                setServoAngle(7, angle); // Channel 5, angle
                delay(50); // Wait for the servo to reach the position        
              }
            }
            
            //Turn Off Mixer
            digitalWrite(relayPin[1],HIGH);

            //Close Pen Back
            for (int angle = 90; angle <= 180; angle += 30) 
            {
              setServoAngle(6, angle); // Channel 5, angle
              delay(50); // Wait for the servo to reach the position        
            }
            delay(1000); // Wait for 1 second
            
            // Break after handling one feeding instance
            break;
          }
        }
      }
    }
  }
  
  // Periodically display debug information
  if (currentMillis - lastDebugTime >= debugInterval) 
  {
    lastDebugTime = currentMillis;
    
    Serial.println("\n\n====== DEBUG INFO ======");
    // Print the current date and time
    Serial.print("Current Date and Time: ");
    Serial.print(now.year(), DEC);
    Serial.print('/');
    Serial.print(now.month(), DEC);
    Serial.print('/');
    Serial.print(now.day(), DEC);
    Serial.print(" ");
    Serial.print(now.hour(), DEC);
    Serial.print(':');
    Serial.print(now.minute(), DEC);
    Serial.print(':');
    Serial.print(now.second(), DEC);
    Serial.println();
    Serial.println("=======================\n");
  }
  delay(500);
}
//CONTROLLING FUNCTIONS

// Function to convert angle to pulse length and set PWM signal
void setServoAngle(uint8_t servoChannel, int angle) 
{
  // Map the angle (0-180) to the pulse length (SERVOMIN-SERVOMAX)
  int pulseLength = map(angle, 0, 180, SERVOMIN, SERVOMAX);
  pwm.setPWM(servoChannel, 0, pulseLength);
  Serial.print("Servo Channel: ");
  Serial.print(servoChannel);
  Serial.print(" | Angle: ");
  Serial.print(angle);
  Serial.print(" | Pulse Length: ");
  Serial.println(pulseLength);
}

void calculateFeedLevels() 
{
  for (int i = 0; i < NUM_SENSORS-1; i++) 
  {
    // Map the distance to feed weight
    if (distance[i] >= MIN_DISTANCE_CM && distance[i] <= MAX_DISTANCE_CM) 
    {
      // Use floating-point mapping instead of integer map()
      feedWeight[i] = MAX_FEED_KG - ((distance[i] - MIN_DISTANCE_CM) * MAX_FEED_KG / (MAX_DISTANCE_CM - MIN_DISTANCE_CM));

      // Calculate the number of days the feed will last
      daysRemaining[i] = feedWeight[i] / FEED_CONSUMPTION_RATE[i];

      preStarterLevel=feedWeight[0];
      starterLevel=feedWeight[1];
      growerLevel=feedWeight[2];
      finisherLevel=feedWeight[3];
          
      // Print feed information
      Serial.print("Feed Type ");
      Serial.print(i);
      Serial.print(": ");
      Serial.print(feedWeight[i],2);
      Serial.print(" kg remaining, will last for ");
      Serial.print(daysRemaining[i],1);
      Serial.println(" days.");
    } 
    else if(distance[i] <= MIN_DISTANCE_CM)
    {
      feedWeight[i]=10;
      Serial.print("Feed Type ");
      Serial.print(i + 1);
      Serial.println(": Full!");
    }
    else if(distance[i] >= MAX_DISTANCE_CM)
    {
      feedWeight[i]=0;
      Serial.print("Feed Type ");
      Serial.print(i + 1);
      Serial.println(": NO STOCK");
    }
  }
}

void calculateWaterLevel()
{
  // Define water tank capacity
  const float MAX_CAPACITY_ML = 10000.0;  // Maximum tank capacity in milliliters
  
  // Calculate the usable height range of the tank
  const float USABLE_HEIGHT_CM = 36 - 10;
  
  // Calculate conversion factor (ml per cm of water height)
  const float ML_PER_CM = MAX_CAPACITY_ML / USABLE_HEIGHT_CM;
  
  if(distance[4] >= 10 && distance[4] <= 36)
  {
    // Calculate water height from sensor reading
    float waterHeight = 36 - distance[4];
    
    // Convert height to milliliters
    waterLevelSys = waterHeight * ML_PER_CM;
    waterLevel = waterLevelSys / 1000.0;
    
    Serial.print("Water Height: ");
    Serial.print(waterHeight, 1);
    Serial.print(" cm | Water Volume: ");
    Serial.print(waterLevel, 2);
    Serial.println(" L");
  }
  else if(distance[4] > 36)
  {
    // Water level too low or tank empty
    waterLevelSys = 0;
    waterLevel = 0;
    Serial.println("Water Level: 0 L (Empty)");
  }
  else if(distance[4] < MIN_DISTANCE_CM)
  {
    // Water level at maximum
    waterLevelSys = MAX_CAPACITY_ML;
    waterLevel = MAX_CAPACITY_ML / 1000.0;
    Serial.print("Water Level: ");
    Serial.print(waterLevel, 1  );
    Serial.println(" mL (Full)");
  }
}

// Check if feed levels will last and calculate days remaining - only notify once per day
void checkFeedLevels() 
{
  // Critical threshold in kg or L
  const float CRITICAL_THRESHOLD = 2.0;

  // Get current day (as days since epoch)
  DateTime now = rtc.now();
  unsigned long today = now.unixtime() / 86400L;
  
  // Static variables to track last notification day for each type
  static unsigned long lastNotifiedPreStarter = 0;
  static unsigned long lastNotifiedStarter = 0;
  static unsigned long lastNotifiedGrower = 0;
  static unsigned long lastNotifiedFinisher = 0;
  static unsigned long lastNotifiedWater = 0;

  // Reset all critical flags
  feedLevelCriticalPreStarter = false;
  feedLevelCriticalStarter = false;
  feedLevelCriticalGrower = false;
  feedLevelCriticalFinisher = false;
  waterLevelCritical = false;

  // Check if each feed type is being used in any instance
  bool isPreStarterUsed = false;
  bool isStarterUsed = false;
  bool isGrowerUsed = false;
  bool isFinisherUsed = false;
  bool isWaterUsed = false;

  // Check instances 1-8 for feed type usage
  for (int i = 1; i <= 8; i++) {
    String feedType;
    String feedPreference;
    
    // Get feed type and preference for this instance
    switch(i) {
      case 1: 
        feedType = instance1FeedType;
        feedPreference = instance1FeedPreference;
        break;
      case 2:
        feedType = instance2FeedType;
        feedPreference = instance2FeedPreference;
        break;
      case 3:
        feedType = instance3FeedType;
        feedPreference = instance3FeedPreference;
        break;
      case 4:
        feedType = instance4FeedType;
        feedPreference = instance4FeedPreference;
        break;
      case 5:
        feedType = instance5FeedType;
        feedPreference = instance5FeedPreference;
        break;
      case 6:
        feedType = instance6FeedType;
        feedPreference = instance6FeedPreference;
        break;
      case 7:
        feedType = instance7FeedType;
        feedPreference = instance7FeedPreference;
        break;
      case 8:
        feedType = instance8FeedType;
        feedPreference = instance8FeedPreference;
        break;
    }

    // Check if this instance is using wet feeding
    if (feedPreference == "Wet") {
      isWaterUsed = true;
    }

    // Check which feed type is being used
    if (feedType == "PreStarter") isPreStarterUsed = true;
    else if (feedType == "Starter") isStarterUsed = true;
    else if (feedType == "Grower") isGrowerUsed = true;
    else if (feedType == "Finisher") isFinisherUsed = true;
  }

  // Only check and notify for feed types that are being used
  if (isPreStarterUsed && preStarterLevel < CRITICAL_THRESHOLD) {
    feedLevelCriticalPreStarter = true;
    if (lastNotifiedPreStarter != today) {
      lastNotifiedPreStarter = today;
      ArduinoCloud.update();
    }
  }
  if (isStarterUsed && starterLevel < CRITICAL_THRESHOLD) {
    feedLevelCriticalStarter = true;
    if (lastNotifiedStarter != today) {
      lastNotifiedStarter = today;
      ArduinoCloud.update();
    }
  }
  if (isGrowerUsed && growerLevel < CRITICAL_THRESHOLD) {
    feedLevelCriticalGrower = true;
    if (lastNotifiedGrower != today) {
      lastNotifiedGrower = today;
      ArduinoCloud.update();
    }
  }
  if (isFinisherUsed && finisherLevel < CRITICAL_THRESHOLD) {
    feedLevelCriticalFinisher = true;
    if (lastNotifiedFinisher != today) {
      lastNotifiedFinisher = today;
      ArduinoCloud.update();
    }
  }
  if (isWaterUsed && waterLevel < CRITICAL_THRESHOLD) {
    waterLevelCritical = true;
    if (lastNotifiedWater != today) {
      lastNotifiedWater = today;
      ArduinoCloud.update();
    }
  }
}

// Function to calculate hog age and recommend feed
String calculateHogAgeAndRecommendFeed(int penNumber) 
{
  if (!isPenReady(penNumber)) 
  {
    Serial.print("Pen ");
    Serial.print(penNumber);
    Serial.println(": Birth date not set or pen not enabled. Cannot recommend feed.");
    return "Unknown";
  }

  // Get current date
  DateTime now = rtc.now();
  
  // Get pen's birth date
  BirthDate birth = hogBirthDate[penNumber - 1];
  DateTime birthDate(birth.birthYear, birth.birthMonth, birth.birthDay, 0, 0, 0);

  // Validate birth date
  if (birthDate > now) {
    Serial.print("Pen ");
    Serial.print(penNumber);
    Serial.println(": Birth date is in the future. Cannot recommend feed.");
    return "Unknown";
  }

  // Calculate age in weeks
  TimeSpan age = now - birthDate;
  int ageInWeeks = age.days() / 7;
  
  String recommendation;
  // Determine feed recommendation
  if (ageInWeeks < 8) 
  {
    recommendation = "Pre-Starter";
  } else if (ageInWeeks < 16) 
  {
    recommendation = "Starter";
  } else if (ageInWeeks < 24) 
  {
    recommendation = "Grower";
  } else 
  {
    recommendation = "Finisher";
  }
  Serial.print("Pen ");
  Serial.print(penNumber);
  Serial.print(": Age in weeks: ");
  Serial.print(ageInWeeks);
  Serial.print(" | Recommended Feed: ");
  Serial.println(recommendation);
  return recommendation;
}

// Function to automatically calculate water amount based on feed type and amount
void autoReccomendWater(int instanceNum) 
{
  String feedType;
  int feedGrams = 0;
  float waterRatio = 0.0;
  float recommendedWater = 0.0;
  String feedPreference = "";
  
  // Get feed type, feed grams, and preference for the specified instance
  switch(instanceNum) 
  {
    case 1:
      feedType = instance1FeedType;
      feedGrams = instance1FeedGrams;
      feedPreference = instance1FeedPreference;
      break;
      
    case 2:
      feedType = instance2FeedType;
      feedGrams = instance2FeedGrams;
      feedPreference = instance2FeedPreference;
      break;
      
    case 3:
      feedType = instance3FeedType;
      feedGrams = instance3FeedGrams;
      feedPreference = instance3FeedPreference;
      break;
      
    case 4:
      feedType = instance4FeedType;
      feedGrams = instance4FeedGrams;
      feedPreference = instance4FeedPreference;
      break;
      
    case 5:
      feedType = instance5FeedType;
      feedGrams = instance5FeedGrams;
      feedPreference = instance5FeedPreference;
      break;
      
    case 6:
      feedType = instance6FeedType;
      feedGrams = instance6FeedGrams;
      feedPreference = instance6FeedPreference;
      break;
      
    case 7:
      feedType = instance7FeedType;
      feedGrams = instance7FeedGrams;
      feedPreference = instance7FeedPreference;
      break;
      
    case 8:
      feedType = instance8FeedType;
      feedGrams = instance8FeedGrams;
      feedPreference = instance8FeedPreference;
      break;
      
    default:
      return; // Invalid instance
  }
  
  // Debug values - print all inputs
  Serial.print("Instance ");
  Serial.print(instanceNum);
  Serial.print(" | Feed Type: '");
  Serial.print(feedType);
  Serial.print("' | Feed Grams: ");
  Serial.print(feedGrams);
  Serial.print(" | Feed Preference: '");
  Serial.print(feedPreference);
  Serial.println("'");
  
  // Calculate recommended water amount based on feed preference
  if(feedPreference.equals("Wet")) 
  {
    Serial.println("  Feed preference is Wet - calculating water");
    
    // Get appropriate water ratio based on feed type
    if (feedType == "PreStarter") {
      waterRatio = PRE_STARTER_WATER_RATIO;
      Serial.print("  Using Pre-Starter ratio: ");
    } else if (feedType == "Starter") {
      waterRatio = STARTER_WATER_RATIO;
      Serial.print("  Using Starter ratio: ");
    } else if (feedType == "Grower") {
      waterRatio = GROWER_WATER_RATIO;
      Serial.print("  Using Grower ratio: ");
    } else if (feedType == "Finisher") {
      waterRatio = FINISHER_WATER_RATIO;
      Serial.print("  Using Finisher ratio: ");
    } else {
      waterRatio = 0.0; // Invalid feed type
      Serial.print("  Unknown feed type, using ratio: ");
    }
    Serial.println(waterRatio);
    
    // Calculate recommended water amount
    recommendedWater = (feedGrams * waterRatio / 100.0);
    Serial.print("  Calculated water: ");
    Serial.print(recommendedWater);
    Serial.println(" mL");
  } 
  else 
  {
    // For dry feed or invalid preference, recommend 0 water
    recommendedWater = 0.0;
    Serial.print("  Feed preference is not Wet ('");
    Serial.print(feedPreference);
    Serial.println("') - setting water to 0");
  }
  
  // Update the WaterSetup cloud variable with the recommended value
  switch(instanceNum) {
    case 1:
      instance1WaterSetup = recommendedWater;
      break;
    case 2:
      instance2WaterSetup = recommendedWater;
      break;
    case 3:
      instance3WaterSetup = recommendedWater;
      break;
    case 4:
      instance4WaterSetup = recommendedWater;
      break;
    case 5:
      instance5WaterSetup = recommendedWater;
      break;
    case 6:
      instance6WaterSetup = recommendedWater;
      break;
    case 7:
      instance7WaterSetup = recommendedWater;
      break;
    case 8:
      instance8WaterSetup = recommendedWater;
      break;
  }
}

// Function to check if a pen is enabled and set up
bool isPenReady(int penNumber) 
{
  if ((penNumber == 1 && !usePen1) || (penNumber == 2 && !usePen2)) 
  {
    Serial.println("Pen " + String(penNumber) + " is disabled via cloud settings.");
    return false;
  }
  if (hogBirthDate[penNumber - 1].birthYear == 0) 
  {
    Serial.println("Pen " + String(penNumber) + " birth date is not set.");
    return false;
  }
  return true;
}

// Populate feeding instance from cloud variables
void updateFeedingInstance(int instanceNumber) 
{
  // Ensure the instance number is valid
  if (instanceNumber < 1 || instanceNumber > MAX_FEEDING_INSTANCES) 
  {
    Serial.println("Invalid instance number");
    return;
  }
  
  // Zero-based index for array
  int idx = instanceNumber - 1;
  
  unsigned long timeInSeconds=0;
  time_t feedingTimestamp = 0;
  struct tm* timeInfo;
  
  // Using a switch statement to handle each instance
  switch (instanceNumber) 
  {
    case 1:
      feedingTimestamp = instance1Time;
      timeInfo = gmtime(&feedingTimestamp);
      
      feedingInstances[idx].feedType = instance1FeedType;
      feedingInstances[idx].preference = instance1FeedPreference;
      feedingInstances[idx].feedGrams = instance1FeedGrams;
      feedingInstances[idx].waterMl = instance1WaterML;
      feedingInstances[idx].scheduleHour = timeInfo->tm_hour;
      feedingInstances[idx].scheduleMinute = timeInfo->tm_min;
      feedingInstances[idx].scheduleSeconds = timeInfo->tm_sec;
      
      // Set instance1Time to seconds since midnight (fixed date: Jan 1, 1970)
      instance1Time = timeInfo->tm_hour * 3600 + timeInfo->tm_min * 60 + timeInfo->tm_sec;
      break;
    
    case 2:
      feedingTimestamp = instance2Time;
      timeInfo = gmtime(&feedingTimestamp);
      
      feedingInstances[idx].feedType = instance2FeedType;
      feedingInstances[idx].preference = instance2FeedPreference;
      feedingInstances[idx].feedGrams = instance2FeedGrams;
      feedingInstances[idx].waterMl = instance2WaterML;
      feedingInstances[idx].scheduleHour = timeInfo->tm_hour;
      feedingInstances[idx].scheduleMinute = timeInfo->tm_min;
      feedingInstances[idx].scheduleSeconds = timeInfo->tm_sec;

      instance2Time = timeInfo->tm_hour * 3600 + timeInfo->tm_min * 60 + timeInfo->tm_sec;
      break;
    
    case 3:
      feedingTimestamp = instance3Time;
      timeInfo = gmtime(&feedingTimestamp);
      
      feedingInstances[idx].feedType = instance3FeedType;
      feedingInstances[idx].preference = instance3FeedPreference;
      feedingInstances[idx].feedGrams = instance3FeedGrams;
      feedingInstances[idx].waterMl = instance3WaterML;
      feedingInstances[idx].scheduleHour = timeInfo->tm_hour;
      feedingInstances[idx].scheduleMinute = timeInfo->tm_min;
      feedingInstances[idx].scheduleSeconds = timeInfo->tm_sec;

      instance3Time = timeInfo->tm_hour * 3600 + timeInfo->tm_min * 60 + timeInfo->tm_sec;
      break;
    case 4:
      feedingTimestamp = instance4Time;
      timeInfo = gmtime(&feedingTimestamp);
      
      feedingInstances[idx].feedType = instance4FeedType;
      feedingInstances[idx].preference = instance4FeedPreference;
      feedingInstances[idx].feedGrams = instance4FeedGrams;
      feedingInstances[idx].waterMl = instance4WaterML;
      feedingInstances[idx].scheduleHour = timeInfo->tm_hour;
      feedingInstances[idx].scheduleMinute = timeInfo->tm_min;
      feedingInstances[idx].scheduleSeconds = timeInfo->tm_sec;

      instance4Time = timeInfo->tm_hour * 3600 + timeInfo->tm_min * 60 + timeInfo->tm_sec;
      break;
    
    case 5:
      feedingTimestamp = instance5Time;
      timeInfo = gmtime(&feedingTimestamp);
      
      feedingInstances[idx].feedType = instance5FeedType;
      feedingInstances[idx].preference = instance5FeedPreference;
      feedingInstances[idx].feedGrams = instance5FeedGrams;
      feedingInstances[idx].waterMl = instance5WaterML;
      feedingInstances[idx].scheduleHour = timeInfo->tm_hour;
      feedingInstances[idx].scheduleMinute = timeInfo->tm_min;
      feedingInstances[idx].scheduleSeconds = timeInfo->tm_sec;
      instance5Time = timeInfo->tm_hour * 3600 + timeInfo->tm_min * 60 + timeInfo->tm_sec;
      break;
    case 6:
      
      feedingTimestamp = instance6Time;
      timeInfo = gmtime(&feedingTimestamp);
      
      feedingInstances[idx].feedType = instance6FeedType;
      feedingInstances[idx].preference = instance6FeedPreference;
      feedingInstances[idx].feedGrams = instance6FeedGrams;
      feedingInstances[idx].waterMl = instance6WaterML;
      feedingInstances[idx].scheduleHour = timeInfo->tm_hour;
      feedingInstances[idx].scheduleMinute = timeInfo->tm_min;
      feedingInstances[idx].scheduleSeconds = timeInfo->tm_sec;
      instance6Time = timeInfo->tm_hour * 3600 + timeInfo->tm_min * 60 + timeInfo->tm_sec;
      break;
    case 7:

      feedingTimestamp = instance7Time;
      timeInfo = gmtime(&feedingTimestamp);
      
      feedingInstances[idx].feedType = instance7FeedType;
      feedingInstances[idx].preference = instance7FeedPreference;
      feedingInstances[idx].feedGrams = instance7FeedGrams;
      feedingInstances[idx].waterMl = instance7WaterML;
      feedingInstances[idx].scheduleHour = timeInfo->tm_hour;
      feedingInstances[idx].scheduleMinute = timeInfo->tm_min;
      feedingInstances[idx].scheduleSeconds = timeInfo->tm_sec;
      instance7Time = timeInfo->tm_hour * 3600 + timeInfo->tm_min * 60 + timeInfo->tm_sec;
      break;
    case 8:

      feedingTimestamp = instance8Time;
      timeInfo = gmtime(&feedingTimestamp);
      
      feedingInstances[idx].feedType = instance8FeedType;
      feedingInstances[idx].preference = instance8FeedPreference;
      feedingInstances[idx].feedGrams = instance8FeedGrams;
      feedingInstances[idx].waterMl = instance8WaterML;
      feedingInstances[idx].scheduleHour = timeInfo->tm_hour;
      feedingInstances[idx].scheduleMinute = timeInfo->tm_min;
      feedingInstances[idx].scheduleSeconds = timeInfo->tm_sec;
      
      instance8Time = timeInfo->tm_hour * 3600 + timeInfo->tm_min * 60 + timeInfo->tm_sec;
      break;
    
    default:
      Serial.println("Invalid instance number: " + String(instanceNumber));
      break;
  }
  
  // Print information about the updated instance
  Serial.print("Updated feeding instance ");
  Serial.print(instanceNumber);
  Serial.print(": ");
  Serial.print(feedingInstances[idx].feedType);
  Serial.print(", ");
  Serial.print(feedingInstances[idx].preference);
  Serial.print(", ");
  Serial.print(feedingInstances[idx].feedGrams);
  Serial.print("g");
  if (feedingInstances[idx].preference == "Wet") 
  {
    Serial.print(", ");
    Serial.print(feedingInstances[idx].waterMl);
    Serial.print("ml");
  }
  Serial.print(" at ");
  Serial.print(feedingInstances[idx].scheduleHour);
  Serial.print(":");
  Serial.print(feedingInstances[idx].scheduleMinute);
  Serial.println();
}

// Function to update hog birth dates from cloud variables
void updateBirthDates() 
{
  // Handle Pen 1
  if (usePen1 && hogBirthDatePen1 > 0) 
  {
    time_t birthTimestamp = hogBirthDatePen1;
    struct tm* timeInfo;
    timeInfo = gmtime(&birthTimestamp);
    
    hogBirthDate[0].birthYear = timeInfo->tm_year + 1900;
    hogBirthDate[0].birthMonth = timeInfo->tm_mon + 1;
    hogBirthDate[0].birthDay = timeInfo->tm_mday;
    
    Serial.print("Pen 1 birth date set to: ");
    Serial.print(hogBirthDate[0].birthYear);
    Serial.print("/");
    Serial.print(hogBirthDate[0].birthMonth);
    Serial.print("/");
    Serial.println(hogBirthDate[0].birthDay);
  }
  
  // Handle Pen 2
  if (usePen2 && hogBirthDatePen2 > 0) 
  {
    time_t birthTimestamp = hogBirthDatePen2;
    struct tm* timeInfo;
    timeInfo = gmtime(&birthTimestamp);
    
    hogBirthDate[1].birthYear = timeInfo->tm_year + 1900;
    hogBirthDate[1].birthMonth = timeInfo->tm_mon + 1;
    hogBirthDate[1].birthDay = timeInfo->tm_mday;
    
    Serial.print("Pen 2 birth date set to: ");
    Serial.print(hogBirthDate[1].birthYear);
    Serial.print("/");
    Serial.print(hogBirthDate[1].birthMonth);
    Serial.print("/");
    Serial.println(hogBirthDate[1].birthDay);
  }
}

// Function to update status LED for a feeding instance
void updateInstanceStatusLed(int instanceNum) 
{
  bool isConfigured = false;
  String feedType = "";
  int feedGrams = 0;
  float waterML = 0.0;
  String feedPreference = "";
  CloudTime instanceTime = 0;
  
  // Get instance parameters
  switch(instanceNum) 
  {
    case 1:
      feedType = instance1FeedType;
      feedGrams = instance1FeedGrams;
      waterML = instance1WaterML;
      feedPreference = instance1FeedPreference;
      instanceTime = instance1Time;
      break;
    case 2:
      feedType = instance2FeedType;
      feedGrams = instance2FeedGrams;
      waterML = instance2WaterML;
      feedPreference = instance2FeedPreference;
      instanceTime = instance2Time;
      break;
    case 3:
      feedType = instance3FeedType;
      feedGrams = instance3FeedGrams;
      waterML = instance3WaterML;
      feedPreference = instance3FeedPreference;
      instanceTime = instance3Time;
      break;
    case 4:
      feedType = instance4FeedType;
      feedGrams = instance4FeedGrams;
      waterML = instance4WaterML;
      feedPreference = instance4FeedPreference;
      instanceTime = instance4Time;
      break;
    case 5:
      feedType = instance5FeedType;
      feedGrams = instance5FeedGrams;
      waterML = instance5WaterML;
      feedPreference = instance5FeedPreference;
      instanceTime = instance5Time;
      break;
    case 6:
      feedType = instance6FeedType;
      feedGrams = instance6FeedGrams;
      waterML = instance6WaterML;
      feedPreference = instance6FeedPreference;
      instanceTime = instance6Time;
      break;
    case 7:
      feedType = instance7FeedType;
      feedGrams = instance7FeedGrams;
      waterML = instance7WaterML;
      feedPreference = instance7FeedPreference;
      instanceTime = instance7Time;
      break;
    case 8:
      feedType = instance8FeedType;
      feedGrams = instance8FeedGrams;
      waterML = instance8WaterML;
      feedPreference = instance8FeedPreference;
      instanceTime = instance8Time;
      break;
  }

  // Check if feed type is valid
  if (feedType.length() == 0 || 
      (feedType != "PreStarter" && feedType != "Starter" && 
       feedType != "Grower" && feedType != "Finisher")) {
    isConfigured = false;
  }
  // Check if feed amount is valid
  else if (feedGrams <= 0) {
    isConfigured = false;
  }
  // Check if time is set
  else if (instanceTime == 0) {
    isConfigured = false;
  }
  // Check water amount for wet feeding
  else if (feedPreference == "Wet" && waterML <= 0) {
    isConfigured = false;
  }
  // Check feed availability based on type
  else if ((feedType == "PreStarter" && preStarterLevel <= 0) ||
           (feedType == "Starter" && starterLevel <= 0) ||
           (feedType == "Grower" && growerLevel <= 0) ||
           (feedType == "Finisher" && finisherLevel <= 0)) {
    isConfigured = false;
  }
  // Check water availability for wet feeding
  else if (feedPreference == "Wet" && waterLevelSys <= 0) {
    isConfigured = false;
  }
    // Check if feed recommendation is 'Unknown'
  else if (feedType == "Unknown") {
    isConfigured = false;
  }
  else {
    isConfigured = true;
  }

  // Update the status LED
  switch(instanceNum) {
    case 1:
      instance1StatusLed = isConfigured;
      break;
    case 2:
      instance2StatusLed = isConfigured;
      break;
    case 3:
      instance3StatusLed = isConfigured;
      break;
    case 4:
      instance4StatusLed = isConfigured;
      break;
    case 5:
      instance5StatusLed = isConfigured;
      break;
    case 6:
      instance6StatusLed = isConfigured;
      break;
    case 7:
      instance7StatusLed = isConfigured;
      break;
    case 8:
      instance8StatusLed = isConfigured;
      break;
  }

  // Print status message
  if (isConfigured) {
    Serial.print("Instance ");
    Serial.print(instanceNum);
    Serial.println(" configured successfully!");
  } else {
    Serial.print("Instance ");
    Serial.print(instanceNum);
    Serial.println(" needs configuration or has insufficient resources!");
  }
}

// Function to handle feed now button press
void handleFeedNow() 
{
  if (feedNowButton==true) 
  {
    // Reset button state early to prevent consecutive executions
    feedNowButton = false;
    ArduinoCloud.update();
    
    // Check if feed type and preference are valid
    if (feedNowFeedType.length() == 0 || 
        (feedNowFeedType != "PreStarter" && feedNowFeedType != "Starter" && 
         feedNowFeedType != "Grower" && feedNowFeedType != "Finisher")) 
    {
      feedNowResponse = "Invalid feed type";
      Serial.println("Invalid feed type selected.");
      
      feedNowButton = false;
      ArduinoCloud.update();
      return;
    }

    if (feedNowFeedPreference != "Wet" && feedNowFeedPreference != "Dry") 
    {
      feedNowResponse = "Invalid feed preference selected.";
      Serial.println("Invalid feed preference selected.");
      
      feedNowButton = false;
      ArduinoCloud.update();
      return;
    }

    // Check if feed amount is valid
    if (feedNowFeedsAmount <= 0) 
    {
      feedNowResponse = "Invalid feed amount.";
      Serial.println("Invalid feed amount.");

      feedNowButton = false;
      ArduinoCloud.update();
      return;
    }

    // Check if water amount is valid for wet feeding
    if (feedNowFeedPreference == "Wet" && feedNowWaterAmount <= 0) 
    {
      feedNowResponse = "Invalid water amount for wet feeding.";
      Serial.println("Invalid water amount for wet feeding.");

      feedNowButton = false;
      ArduinoCloud.update();
      return;
    }

    // Check if water level is sufficient
    if (feedNowFeedPreference == "Wet" && waterLevelSys < feedNowWaterAmount) 
    {
      feedNowResponse = "Insufficient water level for wet feeding.";
      Serial.println("Insufficient water level for wet feeding.");
      feedNowButton = false;
      ArduinoCloud.update();
      return;
    }

    // Check if feed level is sufficient
    if ((feedNowFeedType == "PreStarter" && preStarterLevel*1000 < feedNowFeedsAmount) ||
        (feedNowFeedType == "Starter" && starterLevel*1000 < feedNowFeedsAmount) ||
        (feedNowFeedType == "Grower" && growerLevel*1000 < feedNowFeedsAmount) ||
        (feedNowFeedType == "Finisher" && finisherLevel*1000 < feedNowFeedsAmount)) 
    {
      feedNowResponse = "Insufficient feed level for selected feed type.";
      Serial.println("Insufficient feed level for selected feed type.");
      feedNowButton = false;
      ArduinoCloud.update();
      return;
    }

    // Check if pen is valid
    if (feedNowPen == "Pen1" && usePen1) 
    {
      feedNowResponse = "Feeding now ...";
      Serial.println("Feed now for Pen 1 set with user preferences.");

      //Close Pens First
      for (int angle = 90; angle <= 179; angle += 30) 
      {
        setServoAngle(5, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000);
      for (int angle = 90; angle <= 179; angle += 30) 
      {
        setServoAngle(6, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000); // Wait for 1 second

      //Start Mixer
      digitalWrite(relayPin[1],LOW);
      
      // Dispense feed
      dispenseFeed(feedNowFeedType,feedNowFeedsAmount); 
      
      //Dispense Water
      if(feedNowFeedPreference =="Wet"&&feedNowWaterAmount>=0)
      {
        dispenseWater(feedNowWaterAmount);
      }
      smartDelay(30);

      //Open pen 1      
      for (int angle = 180; angle >= 90; angle -= 30) 
      {
        setServoAngle(5, angle); // Channel 4, angle
        delay(50); // Wait for the servo to reach the position        
      } 
      
      smartDelay(30);

      if(feedNowFeedPreference=="Wet")
      {
        //Open pen 1 Cleaning angle      
        for (int angle = 180; angle >= 0; angle -= 30) 
        {
        setServoAngle(4, angle); // Channel 6, angle
        delay(50); // Wait for the servo to reach the position        
        } 
        delay(1000);
        dispenseWater(150);
        
        smartDelay(30);
    
        //Close Pen 1 Cleaning Back
        for (int angle = 0; angle <= 180; angle += 30) 
        {
          setServoAngle(4, angle); // Channel 6, angle
          delay(50); // Wait for the servo to reach the position        
        }
      }

      //Turn Off Mixer
      digitalWrite(relayPin[1],HIGH);
      
      //Close Pens First
      for (int angle = 90; angle <= 180; angle += 30) 
      {
        setServoAngle(5, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000);
      for (int angle = 90; angle <= 180; angle += 30) 
      {
        setServoAngle(6, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000); // Wait for 1 second
      
      feedNowButton = false;
      ArduinoCloud.update();
      return;
    } 
    else if (feedNowPen == "Pen2" && usePen2) 
    {
      feedNowResponse = "Feeding now ...";
      Serial.println("Feed now for Pen 2 set with user preferences.");

      //Close Pens First
      for (int angle = 90; angle <= 180; angle += 30) 
      {
        setServoAngle(5, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000);
      for (int angle = 90; angle <= 180; angle += 30) 
      {
        setServoAngle(6, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000); // Wait for 1 second
      
      // Dispense feed
      dispenseFeed(feedNowFeedType,feedNowFeedsAmount); 

      //Start Mixer
      digitalWrite(relayPin[1],LOW);
      
      //Dispense Water
      if(feedNowFeedPreference =="Wet"&&feedNowWaterAmount>=0)
      {
        dispenseWater(feedNowWaterAmount);
      }
      smartDelay(30);

      //Open Pen 2
      for (int angle = 180; angle >= 90; angle -= 30) 
      {
        setServoAngle(6, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000); // Wait for 1 second

      smartDelay(30);

      if(feedNowFeedPreference=="Wet")
      {
        //Open pen 2 cleaning angle     
        for (int angle = 180; angle >= 0; angle -= 30) 
        {
          setServoAngle(7, angle); // Channel 5, angle
           delay(50); // Wait for the servo to reach the position        
        } 
        delay(1000);
        
        dispenseWater(150);
        
        smartDelay(30);
  
        //Close Pen 2 cleaning angle Back
        for (int angle = 0; angle <= 180; angle += 30) 
        {
          setServoAngle(7, angle); // Channel 5, angle
          delay(50); // Wait for the servo to reach the position        
        }
      }
      
      //Turn Off Mixer
      digitalWrite(relayPin[1],HIGH);
      
      //Close Pens First
      for (int angle = 90; angle <= 180; angle += 30) 
      {
        setServoAngle(5, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000);
      for (int angle = 90; angle <= 180; angle += 30) 
      {
        setServoAngle(6, angle); // Channel 5, angle
        delay(50); // Wait for the servo to reach the position        
      }
      delay(1000); // Wait for 1 second

      feedNowButton = false;
      ArduinoCloud.update();
      return;
    } 
    else 
    {
      feedNowResponse = "Invalid pen selected.";
      Serial.println("Invalid pen selected.");
      feedNowButton = false;
    ArduinoCloud.update();
    }
    feedNowButton = false;
    ArduinoCloud.update();
  }
  else
  {
    feedNowButton=false;
  }
}

// Function to dispense feed
void dispenseFeed(String feedType, int amount) 
{
  Serial.print("Dispensing ");
  Serial.print(amount);
  Serial.print("g of ");
  Serial.print(feedType);
  
  // Determine which servo to use based on feed type
  int servoChannel;
  
  if (feedType == "PreStarter") 
  {
    servoChannel = 0;  // Servo for Pre-Starter feed
  } 
  else if (feedType == "Starter") 
  {
    servoChannel = 1;  // Servo for Starter feed
  } 
  else if (feedType == "Grower") 
  {
    servoChannel = 2;  // Servo for Grower feed
  } 
  else if (feedType == "Finisher") 
  {
    servoChannel = 3;  // Servo for Finisher feed
  }
  else 
  {
    Serial.println("Invalid feed type for dispensing");
    return;
  }

  // Calculate dispensing time based on amount (assuming 100g takes 5 seconds)
  int dispensingTime = (amount * 5) / 100;
  
  // Open servo for dispensing
  for (int angle = 180; angle >= 90; angle -= 30) 
  {
    setServoAngle(servoChannel, angle); // Channel 5, angle
     delay(50); // Wait for the servo to reach the position        
  }   
  delay(dispensingTime * 100);     // Wait for dispensing
  
  //Close servo for dispensing
  for (int angle = 90; angle <= 180; angle +=30 ) 
  {
    setServoAngle(servoChannel, angle); // Channel 5, angle
    delay(50); // Wait for the servo to reach the position        
  } 

  Serial.println("Feed dispensing completed");
}

// Function to dispense water
void dispenseWater(float amount) 
{
  Serial.print("Dispensing ");
  Serial.print(amount);
  Serial.println("ml of water");

  // Activate water pump relay (relay 2)
  digitalWrite(relayPin[3],LOW);

  // Calculate dispensing time based on amount (assuming 100ml takes 3 seconds)
  int dispensingTime = (amount * 3) / 100;
  
  delay(dispensingTime * 5000);     // Wait for dispensing

  // Deactivate the relay
  digitalWrite(relayPin[3],HIGH);

  Serial.println("Water dispensing completed");
}

//Smart delay function that feeds the watchdog timer while waiting
//This function implements a non-blocking delay that:
//1. Allows background processes to run
//2. Feeds the watchdog timer every 500ms
//3. Provides progress updates every 5 seconds
void smartDelay(int seconds) 
{
  unsigned long startTime = millis();
  unsigned long delayTime = seconds * 1000; // Convert to milliseconds
  
  Serial.print("Smart delay started for ");
  Serial.print(seconds);
  Serial.println(" seconds");
  
  while (millis() - startTime < delayTime) 
  {
    // Feed watchdog every 500ms
    if ((millis() - startTime) % 500 == 0) 
    {
      yield(); // Allow ESP32 background processes to run
      
      // Optional: Print progress every 5 seconds
      if ((millis() - startTime) % 5000 == 0) 
      {
        int elapsed = (millis() - startTime) / 1000;
        int remaining = seconds - elapsed;
        Serial.print("Waiting: ");
        Serial.print(elapsed);
        Serial.print("s elapsed, ");
        Serial.print(remaining);
        Serial.println("s remaining");
      }
    }
    // Short delay to prevent CPU hogging
    delay(10);
  }
  
  Serial.println("Smart delay completed");
}

//Calculates recommended water amount based on feed type and amount for immediate feeding
//Returns the recommended water amount in milliliters
float autoWaterSetNow()
{
  float waterRatio=0;
  float recommendedWater;
  
  // Calculate recommended water amount based on feed preference
  if(feedNowFeedPreference.equals("Wet")) 
  {
    Serial.println("  Feed preference is Wet - calculating water");
    
    // Get appropriate water ratio based on feed type
    if (feedNowFeedType == "PreStarter") 
    {
      waterRatio = PRE_STARTER_WATER_RATIO;
      Serial.print("  Using Pre-Starter ratio: ");
    } 
    else if (feedNowFeedType == "Starter") 
    {
      waterRatio = STARTER_WATER_RATIO;
      Serial.print("  Using Starter ratio: ");
    } 
    else if (feedNowFeedType == "Grower") 
    {
      waterRatio = GROWER_WATER_RATIO;
      Serial.print("  Using Grower ratio: ");
    } 
    else if (feedNowFeedType == "Finisher") 
    {
      waterRatio = FINISHER_WATER_RATIO;
      Serial.print("  Using Finisher ratio: ");
    } 
    else 
    {
      waterRatio = 0.0; // Invalid feed type
      Serial.print("  Unknown feed type, using ratio: ");
    }
    Serial.println(waterRatio);
    
    // Calculate recommended water amount
    recommendedWater = (feedNowFeedsAmount * waterRatio / 100.0);
    Serial.print("  Calculated water: ");
    Serial.print(recommendedWater);
    Serial.println(" mL");
  } 
  else 
  {
    // For dry feed or invalid preference, recommend 0 water
    recommendedWater = 0.0;
    Serial.print("  Feed preference is not Wet ('");
    Serial.print(feedNowFeedPreference);
    Serial.println("') - setting water to 0");
  }
  return recommendedWater;
}

// READ/WRITE FUNCTIONS

void onFeedNowButtonChange()
{
  if (feedNowButton) 
  {
    handleFeedNow();
  }
}

void onFeedNowFeedPreferenceChange()
{
  if (feedNowFeedPreference == "Wet") 
  {
    feedNowWaterAmount = autoWaterSetNow();
  } 
  else if (feedNowFeedPreference == "Dry") 
  {
    feedNowWaterAmount = 0;
  }
  ArduinoCloud.update();
}
void onFeedNowFeedTypeChange()
{
  if(feedNowFeedType=="Auto")
  {
    if(feedNowPen=="Pen1")
    {
      feedNowFeedType=feedPen1;
    }
    else if(feedNowPen=="Pen2")
    {
      feedNowFeedType=feedPen2;
    }
    ArduinoCloud.update();
  }
  if (feedNowFeedPreference == "Wet") 
  {
    feedNowWaterAmount = autoWaterSetNow();
  }
  ArduinoCloud.update();
}
void onFeedNowPenChange()
{
  ArduinoCloud.update();
}

void onFeedNowSetupChange()
{
  if (feedNowSetup == "Auto") 
  {
    DateTime now = rtc.now();
    int currentTimeInSeconds = now.hour() * 3600 + now.minute() * 60 + now.second();
    int nextFeedingTime = -1;
    int nextFeedingInstance = -1;
    
    // Check all instances for the next feeding time
    for (int i = 0; i < MAX_FEEDING_INSTANCES; i++) 
    {
      bool isInstanceValid = false;
      switch(i) 
      {
        case 0: 
          isInstanceValid = instance1StatusLed; 
          break;
        case 1: 
          isInstanceValid = instance2StatusLed; 
          break;
        case 2: 
          isInstanceValid = instance3StatusLed; 
          break;
        case 3: 
          isInstanceValid = instance4StatusLed; 
          break;
        case 4: 
          isInstanceValid = instance5StatusLed; 
          break;
        case 5: 
          isInstanceValid = instance6StatusLed; 
          break;
        case 6: 
          isInstanceValid = instance7StatusLed; 
          break;
        case 7: 
          isInstanceValid = instance8StatusLed; 
          break;
      }
      
      if (isInstanceValid) 
      {
        int instanceTimeInSeconds = feedingInstances[i].scheduleHour * 3600 + 
                                    feedingInstances[i].scheduleMinute * 60 + 
                                    feedingInstances[i].scheduleSeconds;
        
        // Only consider feedings later than current time
        if (instanceTimeInSeconds > currentTimeInSeconds) 
        {
          // If this is the first valid time found or earlier than current next feeding
          if (nextFeedingTime == -1 || instanceTimeInSeconds < nextFeedingTime) 
          {
            nextFeedingTime = instanceTimeInSeconds;
            nextFeedingInstance = i;
          }
        }
      }
    }
    
    if (nextFeedingInstance != -1) 
    {
      // Set feed now parameters based on the next feeding instance
      feedNowFeedType = feedingInstances[nextFeedingInstance].feedType;
      feedNowFeedPreference = feedingInstances[nextFeedingInstance].preference;
      feedNowFeedsAmount = feedingInstances[nextFeedingInstance].feedGrams;
      feedNowWaterAmount = feedingInstances[nextFeedingInstance].waterMl;
      
      // Set pen based on instance number (0-4 for Pen1, 4-7 for Pen2)
      if (nextFeedingInstance <= 4) 
      {
        feedNowPen = "Pen1";
      } 
      else 
      {
        feedNowPen = "Pen2";
      }
      
      // Disable this instance for the rest of the day
      switch(nextFeedingInstance) 
      {
        case 0: instance1StatusLed = false; break;
        case 1: instance2StatusLed = false; break;
        case 2: instance3StatusLed = false; break;
        case 3: instance4StatusLed = false; break;
        case 4: instance5StatusLed = false; break;
        case 5: instance6StatusLed = false; break;
        case 6: instance7StatusLed = false; break;
        case 7: instance8StatusLed = false; break;
      }
      
      feedNowResponse = "Auto mode: Using next scheduled feeding at " + 
                       String(feedingInstances[nextFeedingInstance].scheduleHour) + ":" +
                       String(feedingInstances[nextFeedingInstance].scheduleMinute);
    } 
    else 
    {
      feedNowResponse = "Auto mode: No more feedings scheduled for today";
    }
    
    ArduinoCloud.update();
  }
}

void onFeedNowFeedsAmountChange()
{
  if (feedNowFeedPreference == "Wet") 
  {
    feedNowWaterAmount = autoWaterSetNow();
  }
  ArduinoCloud.update();
}
void onFeedNowWaterAmountChange()
{
  ArduinoCloud.update();
  
}

void onInstance1FeedPreferenceChange()
{
  if(instance1FeedPreference == "Dry")
  {
    instance1WaterML = 0.0;
    ArduinoCloud.update();
  }
  else if(instance1FeedPreference == "Wet")
  {
    autoReccomendWater(1);
    instance1WaterML = instance1WaterSetup; // Use the recommended value
    ArduinoCloud.update();
  }
  updateFeedingInstance(1); 
  updateInstanceStatusLed(1);
}

void onInstance1FeedTypeChange()
{
  if(instance1FeedPreference=="Auto")
  {
    
    instance1FeedType=feedPen1;
    ArduinoCloud.update(); 
  }
  autoReccomendWater(1);
  updateFeedingInstance(1);
  updateInstanceStatusLed(1);
}

void onInstance1FeedGramsChange()
{
  if(instance1FeedGrams < 0)
  {
    instance1FeedGrams = 0;
    ArduinoCloud.update(); 
  } 
  autoReccomendWater(1);
  updateFeedingInstance(1); 
  updateInstanceStatusLed(1);
}

void onInstance1WaterMLChange()
{
  if(instance1FeedPreference=="Dry")
  {
    instance1WaterML=0.0;
    ArduinoCloud.update(); 
  }
  updateFeedingInstance(1); 
  updateInstanceStatusLed(1);
}

void onInstance1TimeChange()
{
  updateFeedingInstance(1); 
  updateInstanceStatusLed(1);
}

void onInstance2FeedPreferenceChange()
{
  if(instance2FeedPreference == "Dry")
  {
    instance2WaterML = 0.0;
    ArduinoCloud.update();
  }
  else if(instance2FeedPreference == "Wet")
  {
    autoReccomendWater(2);
    instance2WaterML = instance2WaterSetup; // Use the recommended value
    ArduinoCloud.update();
  }
  updateFeedingInstance(2); 
  updateInstanceStatusLed(2);
}

void onInstance2FeedTypeChange()
{
  if(instance2FeedType=="Auto")
  {
    instance2FeedPreference=feedPen1;
    ArduinoCloud.update();
  }
  autoReccomendWater(2);
  updateFeedingInstance(2);
  updateInstanceStatusLed(2);
}

void onInstance2FeedGramsChange()
{
  if(instance2FeedGrams < 0)
  {
    instance2FeedGrams = 0;
    ArduinoCloud.update();
  } 
  autoReccomendWater(2);
  updateFeedingInstance(2); 
  updateInstanceStatusLed(2);
}

void onInstance2WaterMLChange()
{
  if(instance2FeedPreference=="Dry")
  {
    instance2WaterML=0.0;
    ArduinoCloud.update();
  }
  updateFeedingInstance(2); 
  updateInstanceStatusLed(2);
}

void onInstance2TimeChange()
{
  updateFeedingInstance(2); 
  updateInstanceStatusLed(2);
}

void onInstance3FeedPreferenceChange()
{
  if(instance3FeedPreference == "Dry")
  {
    instance3WaterML = 0.0;
    ArduinoCloud.update();
  }
  else if(instance3FeedPreference == "Wet")
  {
    autoReccomendWater(3);
    instance3WaterML = instance3WaterSetup; // Use the recommended value
    ArduinoCloud.update();
  }
  updateFeedingInstance(3); 
  updateInstanceStatusLed(3);
}

void onInstance3FeedTypeChange()
{
  if(instance3FeedPreference=="Auto")
  {
    instance3FeedType=feedPen1;
    ArduinoCloud.update(); 
  }
  autoReccomendWater(3);
  updateFeedingInstance(3);
  updateInstanceStatusLed(3);
}

void onInstance3FeedGramsChange()
{
  if(instance3FeedGrams < 0)
  {
    instance3FeedGrams = 0;
    ArduinoCloud.update(); 
  } 
  autoReccomendWater(3);
  updateFeedingInstance(3); 
  updateInstanceStatusLed(3);
}

void onInstance3WaterMLChange()
{
  if(instance3FeedPreference=="Dry")
  {
    instance3WaterML=0.0;
    ArduinoCloud.update(); 
  }
  updateFeedingInstance(3); 
  updateInstanceStatusLed(3);
}

void onInstance3TimeChange()
{
  updateFeedingInstance(3); 
  updateInstanceStatusLed(3);
}

void onInstance4FeedPreferenceChange()
{
  if(instance4FeedPreference == "Dry")
  {
    instance4WaterML = 0.0;
    ArduinoCloud.update();
  }
  else if(instance4FeedPreference == "Wet")
  {
    autoReccomendWater(4);
    instance4WaterML = instance4WaterSetup; // Use the recommended value
    ArduinoCloud.update();
  }
  updateFeedingInstance(4); 
  updateInstanceStatusLed(4);
}

void onInstance4FeedTypeChange()
{
  if(instance4FeedPreference=="Auto")
  {
    instance4FeedType=feedPen1;
    ArduinoCloud.update(); 
  }
  autoReccomendWater(4);
  updateFeedingInstance(4);
  updateInstanceStatusLed(4);
}

void onInstance4FeedGramsChange()
{
  if(instance4FeedGrams < 0)
  {
    instance4FeedGrams = 0;
    ArduinoCloud.update(); 
  } 
  autoReccomendWater(4);
  updateFeedingInstance(4); 
  updateInstanceStatusLed(4);
}

void onInstance4WaterMLChange()
{
  if(instance4FeedPreference=="Dry")
  {
    instance4WaterML=0;
    ArduinoCloud.update(); 
  }
  updateFeedingInstance(4); 
  updateInstanceStatusLed(4);
}

void onInstance4TimeChange()
{
  updateFeedingInstance(4); 
  updateInstanceStatusLed(4);
}

void onInstance5FeedPreferenceChange()
{
  if(instance5FeedPreference == "Dry")
  {
    instance5WaterML = 0.0;
    ArduinoCloud.update();
  }
  else if(instance5FeedPreference == "Wet")
  {
    autoReccomendWater(5);
    instance5WaterML = instance5WaterSetup; // Use the recommended value
    ArduinoCloud.update();
  }
  updateFeedingInstance(5); 
  updateInstanceStatusLed(5);
}

void onInstance5FeedTypeChange()
{
  if(instance5FeedPreference=="Auto")
  {
    instance5FeedType=feedPen2;
    ArduinoCloud.update(); 
  }
  autoReccomendWater(5);
  updateFeedingInstance(5);
  updateInstanceStatusLed(5);
}

void onInstance5FeedGramsChange()
{
  if(instance5FeedGrams < 0)
  {
    instance5FeedGrams = 0;
    ArduinoCloud.update(); 
  } 
  autoReccomendWater(5);
  updateFeedingInstance(5); 
  updateInstanceStatusLed(5);
}

void onInstance5WaterMLChange()
{
  if(instance5FeedPreference=="Dry")
  {
    instance5WaterML=0;
    ArduinoCloud.update(); 
  }
  updateFeedingInstance(5); 
  updateInstanceStatusLed(5);
}


void onInstance5TimeChange()
{
  updateFeedingInstance(5); 
  updateInstanceStatusLed(5);
}

void onInstance6FeedPreferenceChange()
{
  if(instance6FeedPreference == "Dry")
  {
    instance6WaterML = 0.0;
    ArduinoCloud.update();
  }
  else if(instance6FeedPreference == "Wet")
  {
    autoReccomendWater(6);
    instance6WaterML = instance6WaterSetup; // Use the recommended value
    ArduinoCloud.update();
  }
  updateFeedingInstance(6); 
  updateInstanceStatusLed(6);
}

void onInstance6FeedTypeChange()
{
  if(instance6FeedPreference=="Auto")
  {
    instance6FeedType=feedPen2;
    ArduinoCloud.update(); 
  }
  autoReccomendWater(6);
  updateFeedingInstance(6);
  updateInstanceStatusLed(6);
}

void onInstance6FeedGramsChange()
{
  if(instance6FeedGrams < 0)
  {
    instance6FeedGrams = 0;
    ArduinoCloud.update(); 
  } 
  autoReccomendWater(6);
  updateFeedingInstance(6); 
  updateInstanceStatusLed(6);
}

void onInstance6WaterMLChange()
{
  if(instance6FeedPreference=="Dry")
  {
    instance6WaterML=0;
    ArduinoCloud.update(); 
  }
  updateFeedingInstance(6); 
  updateInstanceStatusLed(6);
}

void onInstance6TimeChange()
{
  updateFeedingInstance(6); 
  updateInstanceStatusLed(6);
}

void onInstance7FeedPreferenceChange()
{
  if(instance7FeedPreference == "Dry")
  {
    instance7WaterML = 0.0;
    ArduinoCloud.update();
  }
  else if(instance7FeedPreference == "Wet")
  {
    autoReccomendWater(7);
    instance7WaterML = instance7WaterSetup; // Use the recommended value
    ArduinoCloud.update();
  }
  updateFeedingInstance(7); 
  updateInstanceStatusLed(7);
}

void onInstance7FeedTypeChange()
{
  if(instance7FeedPreference=="Auto")
  {
    instance7FeedType=feedPen2;
    ArduinoCloud.update(); 
  }
  autoReccomendWater(7);
  updateFeedingInstance(7);
  updateInstanceStatusLed(7);
}

void onInstance7FeedGramsChange()
{
  if(instance7FeedGrams < 0)
  {
    instance7FeedGrams = 0;
    ArduinoCloud.update(); 
  } 
  autoReccomendWater(7);
  updateFeedingInstance(7); 
  updateInstanceStatusLed(7);
}

void onInstance7WaterMLChange()
{
  if(instance7FeedPreference=="Dry")
  {
    instance7WaterML=0.0;
    ArduinoCloud.update(); 
  }
  updateFeedingInstance(7); 
  updateInstanceStatusLed(7);
}

void onInstance7TimeChange()
{
  updateFeedingInstance(7); 
  updateInstanceStatusLed(7);
}

void onInstance8FeedPreferenceChange()
{
  if(instance8FeedPreference == "Dry")
  {
    instance8WaterML = 0.0;
    ArduinoCloud.update();
  }
  else if(instance8FeedPreference == "Wet")
  {
    autoReccomendWater(8);
    instance8WaterML = instance8WaterSetup; // Use the recommended value
    ArduinoCloud.update();
  }
  updateFeedingInstance(8); 
  updateInstanceStatusLed(8);
}

void onInstance8FeedTypeChange()
{
  if(instance8FeedPreference=="Auto")
  {
    instance8FeedType=feedPen2;
    ArduinoCloud.update(); 
  }
  autoReccomendWater(8);
  updateFeedingInstance(8);
  updateInstanceStatusLed(8);
}

void onInstance8FeedGramsChange()
{
  if(instance8FeedGrams < 0)
  {
    instance8FeedGrams = 0;
    ArduinoCloud.update(); 
  }
  autoReccomendWater(8);
  updateFeedingInstance(8); 
  updateInstanceStatusLed(8);
}

void onInstance8WaterMLChange()
{
  if(instance8FeedPreference=="Dry")
  {
    instance8WaterML=0;
    ArduinoCloud.update(); 
  }
  updateFeedingInstance(8); 
  updateInstanceStatusLed(8);
}

void onInstance8TimeChange()
{
  updateFeedingInstance(8); 
  updateInstanceStatusLed(8);
}

void onUsePen1Change()
{
  
}
void onUsePen2Change()
{
  
}

void onHogBirthDatePen1Change()
{
  updateBirthDates();
}

void onHogBirthDatePen2Change()
{
  updateBirthDates();
}

void onCriticalFeedTypeChange(){}
void onFeedingExecuted1Change(){}
void onFeedingExecuted2Change(){}
void onFeedingExecuted3Change(){}
void onFeedingExecuted4Change(){}
void onFeedingExecuted5Change(){}
void onFeedingExecuted6Change(){}
void onFeedingExecuted7Change(){}
void onFeedingExecuted8Change(){}
void onFeedLevelCriticalPreStarterChange(){}
void onFeedLevelCriticalStarterChange(){}
void onFeedLevelCriticalGrowerChange(){}
void onFeedLevelCriticalFinisherChange(){}
void onWaterLevelCriticalChange(){}