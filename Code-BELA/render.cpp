/* PROJECT Settings
 * Block 128 <<< NECESSARY FOR LED WRITES TO WORK BC BELA REASONS
 * analog channels 4 
 * Analog samples 44,100 
 * digital channels 16
 * SET GUI TO SAMPLE BANK ONE FOR AUDIO FILES CURRENTLY
 * Samples should be 90 secs at 44,100 16bit. 
 * Currently first two slots are empty, then:
 * Bank 0 L -> empty, R -> empty
 * Bank 1 L -> s10.aif, R -> s11.aif
 * Bank 2 L -> s20.aif, R -> s21.aif
 * See Line 69 to change files loaded.
 */

#include <Bela.h>
#include <libraries/Scope/Scope.h>
#include <linux/input.h>
#include <fcntl.h>
#include <unistd.h>
#include <atomic>
#include <thread>
#include <vector>
#include <string>
#include <cstring>
#include <cstdio>
#include <memory>
#include <cmath>

// from orginal Tangiballs
#include <math.h>
#include <vector>
// #include <libraries/Scope/Scope.h>
#include <libraries/Biquad/QuadBiquad.h>
#include <libraries/AudioFile/AudioFile.h>
#include <libraries/math_neon/math_neon.h>


bool clear;	
bool save;

struct MouseState {
	std::atomic<int> dx{0};
	std::atomic<int> dy{0};
	std::atomic<int> wheel{0};
	std::atomic<bool> left{false};
	std::atomic<bool> right{false};
};

std::vector<std::unique_ptr<MouseState>> mice;
std::vector<int> mouseFDs;
std::vector<std::thread> mouseThreads;
std::atomic<bool> running{true};

// ************ BUFFERY ***********************
#define PLAYBUFFERSIZE 44100	// four seconds to test - ~0.7Mb 
#define YBUFFERNUMBER 90
#define DEGREESPERBUFFER 4		// MUST = 360 / YBUFFERNUMBER
#define	FILEBUFFERS 6			// number of total samples
// ********** Tangiballs **********************
#define BALLCOUNT 2
// 122.5 = 44100 / 360 (ticks per rotation), to approximate audio frames per tick at 1sec / rotation
// SOMEHOW IT'S 678 ticks/rotation IN THE ARDUINO CODE FOR SPATIAL USE, CHECK ENCODER LIB???
#define TICSPERCYCLE 128	

std::string gFilename[] = {"Empty90.aif", "Empty90.aif", "s10.aif", "s11.aif", "s20.aif",  "s21.aif"}; 

// **************BIQUAD SECTION**********
// biquad filters
Biquad hpFilter[2];
Biquad lpFilter[2];
float lpFreq = 14000.0; 
float hpFreq = 40.0; 
float lpQ = 2.0;
float hpQ = 1.0;

// Pin assigns based on easier routing of traces in kiCad
const int kLedPin_L_top = 12;    // PCB Check Passed
const int kLedPin_L_side = 9;    // PCB Check Passed
const int kLedPin_L_rec = 13;    // PCB Check Passed
const int kLedPin_L_hold = 10;   // PCB Check Passed
const int kButtPin_L_rec = 6;        // Schematic Reversed?
const int kButtPin_L_hold = 11;  // PCB Check Passed
const int kButtPin_L_sample = 8; // PCB Check Passed
const int kLedPin_R_top = 0;     // PCB Check Passed
const int kLedPin_R_side = 3;    // PCB Check Passed
const int kLedPin_R_rec = 5;     // PCB Check Passed
const int kLedPin_R_hold = 2;    // PCB Check Passed
const int kButtPin_R_rec = 7;       // Schematic Reversed?
const int kButtPin_R_hold = 1;   // PCB Check Passed
const int kButtPin_R_sample = 4; // PCB Check Passed

const int kButtPin_bank0 = 14;   // PCB Check Passed
const int kButtPin_bank2 = 15;   // PCB Check Passed

// Analog ins
const int knob_inThru = 3;       // PCB Check Passed
const int knob_headOff = 0;      // PCB Check Passed
const int knob_lvlL = 2;         // PCB Check Passed
const int knob_lvlR = 1;         // PCB Check Passed

// *********** GENERAL GLOBALS ****************
// SUMS TOTAL CHANGE AT LOWER FREQUENCY
// RESOLUTION IS NOT GREAT ENOUGH FOR PER SAMPLE OR PER BLOCK ACCURACY
// 1024 frames (45 windows / s) seems a good balance
int sumFrames = 1024; // check every 8 blocks at 256 size ; //check 30/s  2940; // check value 15/sec
long long int lastTime = 0;

std::vector<float> inBuf;
float playBuffer[FILEBUFFERS][YBUFFERNUMBER][PLAYBUFFERSIZE];
float recAccum[YBUFFERNUMBER][PLAYBUFFERSIZE];
float recWeights[YBUFFERNUMBER][PLAYBUFFERSIZE];

bool switchTrackDown = false;
bool switchTrack = false;
bool switchPriorState = false;

// bool record = false;
bool recPrior = false;
bool leftShifted = false;

// instantiate the scope
Scope scope;

int gAudioFramesPerAnalogFrame = 0;
float tempFrac;

class TrackBall
{
	// From.raw input
	signed int _x, _y, lastX, lastY;
	
	// Computed
	signed int dif[2], lastDif[2]; 
	float velocity[2], lastVelocity[2]; // 0: X, 1: Y
	float velocityMax[2];				// Running tally of max velocity
	
	int ringSize = 8;					// velocity smoothing ring buffer
	signed int velocities[2][8];		// note ringSize, maybe make #define
	int ringIDX;
	bool holdVelocity = true;

	float yFader, angleTo, angleFrom;	// Last and current angle for track cross-Fading
	
	int activeBuffer;					// Which loaded audio sample
	float chanBuffer;					// Which track as float
	int channelLow, channelHigh;		// Low and high track for cross-Fading
	
	
	double samplePtr;					// Current sampling frame
	double sampleTo, sampleFrom; 
	
	bool record;
	float headOffset = 1.0f;			// 0-180Degrees offset from recording at playhead location along vertical line
	float oldOffset = headOffset;
	bool fadeHead = false;
	
	bool reverse = false;
	// bool toTheRight = false;
	bool mute = true;

	float inFade, speedFade;
	float speedSampleAvgCount = 16; 	// per update
	float inSigmoid;
	bool fadeIn, fadeOut;
	float lastSig;
	
	bool recInitialized;

	// for scoping things without writing a function for every variable.
	float floatProbe;

	
	int intProbe;

	public:
	
	float recProbeX;
	float recProbeY;
	float iNorm;
	
	void shiftBuffer(int increment){
		activeBuffer += increment;
		if (activeBuffer >= FILEBUFFERS) activeBuffer = 0;
	}
	void setRecord(bool state){	record = state; }
	void setHold(bool state)  { holdVelocity = state; }
	void setBuffer(int newBuffer){	activeBuffer = newBuffer;	}
	void setHeadOffset(float offsetVal){
		if (offsetVal != headOffset){
			oldOffset = headOffset;
			headOffset = offsetVal; 
			fadeHead = true;
		} else fadeHead = false;
	}
	void ingestX(int x){	_x = x;	}
	void ingestY(int y){	_y = y;	}
	
	// to avoid more expensive fmod within loops which uses expensive fp logic emulation for BELA
	// somehow this just crashes the fuck out of BELA though.
	double wrapCoord(double val, double maxVal) {
		
		if (val >= maxVal) val -= maxVal;
	    else if (val < 0.0) val += maxVal;
	    
	    return val;
	}
	

	void update(){
		
		// Computes sliding window average velocity to make
		// synthesized average position to minimize stuttering
		// at slow speeds
		dif[0] = _x - lastX;
		dif[1] = _y - lastY;

		mute = (dif[0] == 0);
		
		float deltaDif = float(abs(dif[0] - lastDif[0]));
		
		ringIDX = ( ringIDX + 1 ) % ringSize;
		
		
		for (int xy=0; xy<2; xy++){			// 0 => X; 1 => Y
		
		
			if (holdVelocity) {
				if (dif[xy] != 0){
					if (abs(dif[xy]) > abs(lastDif[xy])){					// is moving faster
						velocities[xy][ringIDX] = dif[xy];
					}
					else if (dif[xy] > 0){									// prevent div by 0								
						if (deltaDif / abs(dif[xy]) > 2.0)	{				// is changing quickly (ie. via manipulation)?
							dif[xy] = (dif[xy] +  (9 * lastDif[xy])) / 10;	// weighted average ?
							velocities[xy][ringIDX] = dif[xy];
						}
					} else {
						velocities[xy][ringIDX] = lastDif[xy];
					}
				}
			} else {
				velocities[xy][ringIDX] = lastDif[xy] * 0.95f;				// mix in fade to 0 to minimize jumps at low speed.
				
			}						
			
			
			float velocitySum = 0.0;
			for (int ringPtr = 0; ringPtr < ringSize; ringPtr++){	// add all velocities together
				velocitySum += float(velocities[xy][ringPtr]);
			}
			
			velocity[xy] = (velocitySum/ringSize) * 0.4;			// Current velocity is the average, scaled by data-in rate of trackballs

			
			if (abs(velocity[xy]) > velocityMax[xy])
				velocityMax[xy] = abs(velocity[xy]);				// Running max, only for normalized monitoring
			
			lastDif[xy] = dif[xy];
			
			reverse = (dif[0] < 0);									// Needed for record
			// toTheRight = (dif[1] < 0);
			
			// Volume fade in/out only from x motion
			if (xy == 0){ 
				speedFade = min(
					((speedFade * (speedSampleAvgCount - 1)) + sqrt(abs(velocity[0]))) / speedSampleAvgCount,  1.0);
				
				if (velocity[0] == 0) {
					if (abs(lastVelocity[0]) != 0 ){
						fadeOut = true;
						fadeIn = false;
					}
				} else {
					if (lastVelocity[0] == 0){
						fadeIn = true;
						fadeOut = false;
					}
				}
				
				sampleFrom = sampleTo;
				sampleTo += velocity[0];
				
				
				floatProbe = lastVelocity[0] - velocity[0];
			} else {								// CHANNEL BLEND
				
				angleFrom = angleTo;
				angleTo += velocity[1]; // * 0.5f;			// scaled to 2/3, is estimate  TEST!!!.
				
			}

			lastVelocity[xy] = velocity[xy];
		}


		lastX = _x;
		lastY = _y;
	}

	// occurs per frame instead of frame batch bc fast motions need to handle a bigger input buffer
	float recAudioSmooth(float (&buffers)[FILEBUFFERS][YBUFFERNUMBER][PLAYBUFFERSIZE], double blendNorm, float nNorm, float sampleIn){

			
			static double	lastRcdPtr;		// to fade between frames when moving too fast (more than 1 sample/frame)
			static double	lastSampleIn;	// to fade between samples when moving too fast
			static int		lastChanLo;		// might need now that channels are also velocity smoothed
			static double	lastYFader;
			static double	lastHeadShift;

			double rcdPtr = samplePtr;		// double from 0 to channel sample length (44.1k), placement from playhead
			
			if (!recInitialized) {			// on the first frame set "lasts" so there isn't a huge leap with the accumulators
			    lastRcdPtr = rcdPtr;
			    lastSampleIn = sampleIn;
			    lastChanLo = channelLow;
			    lastYFader = yFader;
			    lastHeadShift = headOffset;
			
			    recInitialized = true;
			
			    recProbeY = (float(channelLow) + yFader) / YBUFFERNUMBER * 2.0f - 1.0f;
			
			    recProbeX = rcdPtr / PLAYBUFFERSIZE * 2.0f - 1.0f;
			
			    return 0.0f;
			}
			
			// this offset move the record head in relation to the play head
			double headShift = headOffset;
			if (fadeHead) headShift = (nNorm * headOffset) + ((1.0f - nNorm) * oldOffset);
			headShift *= double(PLAYBUFFERSIZE);
			
			double prevX = lastRcdPtr + lastHeadShift;
			double currX = rcdPtr + headShift;
			
			double signedDistX = currX - prevX;
			
			// float signedDistX = lastRcdPtr-rcdPtr;
			
			// clear up looping issues
			if (signedDistX > float(PLAYBUFFERSIZE) * 0.5) signedDistX -= float(PLAYBUFFERSIZE);
			else if (signedDistX < float(-PLAYBUFFERSIZE) * 0.5) signedDistX += float(PLAYBUFFERSIZE);
			
			// signed int signedDistY = channelLow-lastChanLo;
			double signedDistY = ((double)channelLow + yFader) - ((double)lastChanLo + lastYFader);
			// clear up looping issues
			if (signedDistY >= float(YBUFFERNUMBER) * 0.5) signedDistY -= float(YBUFFERNUMBER);
			else if (signedDistY < float(-YBUFFERNUMBER) * 0.5) signedDistY += float(YBUFFERNUMBER);
			double distanceX = fabs(signedDistX);
			double distanceY = fabs(signedDistY);
			

			// ------------------------------------------------------------------
			// Accumulating recorder
			//
			// Deposit the input sample along the trajectory from the previous
			// record position to the current position.  Each deposition point
			// is bilinearly distributed across the surrounding 2x2 grid.
			//
			// recAccum stores:
			//      sum(sample * spatialWeight)
			//
			// recWeights stores:
			//      sum(spatialWeight)
			//
			// The actual recording buffer is the normalized result:
			//      recAccum / recWeights
			//
			// + oversampling
			//		scales from slow to fast speeds 
			//		slower => higher oversampling
			//		faster => no oversampling (due to processing concerns)
			//
			// ------------------------------------------------------------------
			
			const double oversampleMax = 8.0;   // multiplier at low path length
			const double oversampleMin = 1.0;   // multiplier at high path length
			const double pathRangeLow  = 1.0;   // full oversampling below this
			const double pathRangeHigh = 3.0;   // minimum oversampling above this
			const double baseSpacing   = 2.0;
			
			double pathLength = hypot(signedDistX, signedDistY);
			
			double t = (pathLength - pathRangeLow) /
			           (pathRangeHigh - pathRangeLow);
			t = max(0.0, min(1.0, t));
			
			// smooth transition from oversampleMax -> oversampleMin, simple smoothstep function
			t = t * t * (3.0 - 2.0 * t);
			
			double oversample = oversampleMax
			                  + (oversampleMin - oversampleMax) * t;
			
			double spacing = baseSpacing * oversample;
			int distance = max(1, (int)ceil(pathLength / spacing));
			
			double depositionWeight = pathLength / (double)distance;
			
			double chanStart = (double)lastChanLo + lastYFader;
			
			// Follow the shortest path around the circular Y dimension.
			double yDelta = signedDistY;
			
			if (yDelta > YBUFFERNUMBER * 0.5)
			    yDelta -= YBUFFERNUMBER;
			else if (yDelta < -YBUFFERNUMBER * 0.5)
			    yDelta += YBUFFERNUMBER;
			
			// Walk along the trajectory.
			for (int i = 0; i < distance; ++i) {
			
			    double t = ((double)i + 0.5) / (double)distance; // midpoint sampling, also why < distance not <=
			
			    // --------------------------------------------------------------
			    // Audio interpolation along the trajectory
			    // --------------------------------------------------------------
			
			    double smoothWeight = t; // no audible result from the better: = 0.5 - 0.5 * cos(t * M_PI);
			
			    float interpolatedSample = (float)((double)lastSampleIn * (1.0 - smoothWeight)
			            				 + (double)sampleIn    * smoothWeight);
			            				 
			
			    // --------------------------------------------------------------
			    // X position
			    // --------------------------------------------------------------
			
			    double x = prevX + signedDistX * t; // lastRcdPtr + headShift
			    x = wrapCoord(x, (double)PLAYBUFFERSIZE);
			    if (x < 0.0) x += PLAYBUFFERSIZE;
			
			    int x0 = (int)floor(x);
			    int x1 = x0 + 1;
			
			    if (x1 >= PLAYBUFFERSIZE) x1 = 0;
			
			    double xf = x - (double)x0;
			
			
			    // --------------------------------------------------------------
			    // Y position
			    // --------------------------------------------------------------
			
			    double y = chanStart + yDelta * t;
			    y = wrapCoord(y, (double)YBUFFERNUMBER);
			    if (y < 0.0) y += YBUFFERNUMBER;
			
			    int y0 = (int)floor(y);
			    int y1 = y0 + 1;
			
			    if (y1 >= YBUFFERNUMBER) y1 = 0;
			
			    double yf = y - (double)y0;
			
			
			    // --------------------------------------------------------------
			    // Bilinear weights
			    // --------------------------------------------------------------
			
			    float w00 = (float)((1.0 - xf) * (1.0 - yf));
			    float w10 = (float)(xf * (1.0 - yf));
			    float w01 = (float)((1.0 - xf) * yf);
			    float w11 = (float)(xf * yf);
			
			
			    // --------------------------------------------------------------
			    // Accumulate samples [//with local accumulation decay?]
			    // --------------------------------------------------------------
				// const float decay = 1.0f;
				
			    recAccum[y0][x0] += interpolatedSample * w00 * depositionWeight; // * decay;
			    recWeights[y0][x0] += w00 * depositionWeight;// * decay;

			    recAccum[y0][x1] += interpolatedSample * w10 * depositionWeight;// * decay;
			    recWeights[y0][x1] += w10 * depositionWeight;// * decay;
			
			    recAccum[y1][x0] += interpolatedSample * w01 * depositionWeight;// * decay;
			    recWeights[y1][x0] += w01 * depositionWeight;// * decay;
			
			    recAccum[y1][x1] += interpolatedSample * w11 * depositionWeight;// * decay;
			    recWeights[y1][x1] += w11 * depositionWeight;// * decay;
			    
			    // --------------------------------------------------------------
			    // Update normalized recording buffer, with div by 0 protections
			    // --------------------------------------------------------------
			

			    buffers[activeBuffer][y0][x0] = (recWeights[y0][x0] > 0.000001f) 
			           ? recAccum[y0][x0] / recWeights[y0][x0]
			           : 0.0f; 
			           
			    buffers[activeBuffer][y0][x1] = (recWeights[y0][x1] > 0.000001f) 
			           ? recAccum[y0][x1] / recWeights[y0][x1]
			           : 0.0f; 
			           
			    buffers[activeBuffer][y1][x0] = (recWeights[y1][x0] > 0.000001f) 
			           ? recAccum[y1][x0] / recWeights[y1][x0]
			           : 0.0f;
			           
			    buffers[activeBuffer][y1][x1] = (recWeights[y1][x1] > 0.000001f) 
			           ? recAccum[y1][x1] / recWeights[y1][x1]
			           : 0.0f;  

			}
			
			int eraseD = (int)ceil(fmax(distanceX, distanceY));
			if (eraseD < 1) eraseD = 1; // fp edge case safety
			int oneEightyX = int(PLAYBUFFERSIZE * 0.5);
			int oneEightyY = int(YBUFFERNUMBER * 0.5);
			
			// ************** don't oversample weights clearing, that's silly *****************
			for (int i = 0; i <= eraseD ; ++i){
				
				// REPEAT ALL THE POSITIONINGS FROM BEFORE, MORE REDUNDANT LINES, YAY!
				// But simplified a bit.
		
			    double t = (double)i / (double)eraseD;

			    // X position --------------------------------------------------------------
			    double x = lastRcdPtr + headShift + oneEightyX + signedDistX * t;
			    x = fmod(x, (double)PLAYBUFFERSIZE);
			    if (x < 0.0) x += PLAYBUFFERSIZE;
			
			    int x0 = (int)floor(x);
			    int x1 = x0 + 1;
			
			    if (x1 >= PLAYBUFFERSIZE) x1 = 0;
			
			    // Y position --------------------------------------------------------------
			    double y = chanStart + oneEightyY + signedDistY * t;
			    y = fmod(y, (double)YBUFFERNUMBER);
			    if (y < 0.0) y += YBUFFERNUMBER;
			
			    int y0 = (int)floor(y);
			    int y1 = y0 + 1;
			
			    if (y1 >= YBUFFERNUMBER) y1 = 0;
							
				// ------------------------------------------------------------
				// Clear accumulations 180-degrees from record location
				// ------------------------------------------------------------

				recAccum[y0][x0] = 0.0f;
				recWeights[y0][x0] = 0.0f;
				
				recAccum[y0][x1] = 0.0f;
				recWeights[y0][x1] = 0.0f;
				
				recAccum[y1][x0] = 0.0f;
				recWeights[y1][x0] = 0.0f;
				
				recAccum[y1][x1] = 0.0f;
				recWeights[y1][x1] = 0.0f;

			}
				
			recProbeY = (float(channelLow)+yFader) / YBUFFERNUMBER * 2.0 - 1.0 ;
			recProbeX = rcdPtr / PLAYBUFFERSIZE * 2.0 - 1.0;
			
			lastSampleIn = sampleIn;
			lastRcdPtr = rcdPtr;
			lastChanLo = channelLow;
			lastYFader = yFader;
			lastHeadShift = headShift;
			return distanceX;
	}
	
	void deinitializeRecord(){
		recInitialized = false;
	}	

	// Computes audio playback
	float computeAudio(float (&buffers)[FILEBUFFERS][YBUFFERNUMBER][PLAYBUFFERSIZE], double blendNorm){
			
		float sig = 0.0;
		
		if (!fadeOut && ((inFade > 0) || (fadeIn))){

			samplePtr = map(blendNorm, 0.0, 1.0, sampleFrom * 128.0, sampleTo * 128.0);
			samplePtr = fmod(samplePtr, PLAYBUFFERSIZE);
			if (samplePtr < 0) 
				samplePtr = PLAYBUFFERSIZE + samplePtr;
			
			int indexBelow = floorf(samplePtr); 
			
			// Wrap/boundary protection for both indices right away
			if (indexBelow < 0) {
			    indexBelow = PLAYBUFFERSIZE + (indexBelow % PLAYBUFFERSIZE);
			} else if (indexBelow >= PLAYBUFFERSIZE) {
			    indexBelow %= PLAYBUFFERSIZE;
			}
			
			int indexAbove = (indexBelow + 1) % PLAYBUFFERSIZE;
			
			float fractionAbove = samplePtr - floorf(samplePtr);
			float fractionBelow = 1.0f - fractionAbove;
			
			tempFrac = fractionAbove;    // for SCOPE
			
			float angle = map(blendNorm, 0.0, 1.0, angleFrom, angleTo);
			
			angle = fmod(angle, 360.0f);
			if (angle < 0) angle += 360;
			
			chanBuffer = angle / (float)DEGREESPERBUFFER; 
			channelLow = floorf(chanBuffer);
			channelHigh = (channelLow + 1) % YBUFFERNUMBER;
			yFader = chanBuffer - floorf(chanBuffer);
			

			sig = (buffers[activeBuffer][channelLow][indexBelow] * fractionBelow +
				   buffers[activeBuffer][channelLow][indexAbove] * fractionAbove) * (1.0 - yFader);
					
			sig += (buffers[activeBuffer][channelHigh][indexBelow] * fractionBelow +
					buffers[activeBuffer][channelHigh][indexAbove] * fractionAbove) * (yFader);
			
			sig *= speedFade;
			lastSig = sig;
			
			if (fadeIn){	
				inFade += 0.001;
				inSigmoid = linToSmoothstep(inFade);
				sig *= inSigmoid;
				
				if (inFade >= 1){
					inFade = 1.0f;
					fadeIn = false;
				}
			}
			
			return sig;
			 
		} else if (fadeOut){
			inFade -= 0.001;
			inSigmoid = linToSmoothstep(inFade);
			lastSig *= inSigmoid;
				
			if (inFade <= 0.0){
				fadeOut = 0.0f;
				fadeOut = false;
			}
			
			return lastSig;
		} else {
			return 0.0;
		}
	}
	
	bool changed(){
		return (dif[0] != 0);
	}
	
	double computeSineFromLinear(double in){
		double out = in;
		out = (out - 0.5) * M_PI;
		out = (sinf_neon(out) * 0.5) + 0.5;
		return out;
	}
	
	float linToSmoothstep(float in){
		return in * in * (3.0 - 2.0 * in) ;
	}
	
	// Read Specific Values for Plotting
	double readPtrNorm(){ 
		return map(samplePtr, 0.0, 44100, 0.0, 1.0);
	}
	float readChnNorm(){
		float mx = float(YBUFFERNUMBER);
		float chNorm = map(float(channelLow), 0.0, mx, 0.0, 1.0 );
		return chNorm;
	}
	float readVelNorm(){	// variable normalization based on max velocityMax
		return velocity[0]/velocityMax[0];
	}
	float readYFader(){
		return yFader;
	}
	float readInFade(){
	 	//return inFade;
		 return inSigmoid;
		//return lastSig;
	}
	float readXNorm(){
		float tmp = float(_x);
		return tmp/360.0f;
	}
	float readYNorm(){
		float tmp = float(_y);
		return tmp/90.0f;
	}
	
	float readAngleFrom(){	
		
		int tmp = angleFrom;
		tmp = tmp %360; 
		if (tmp < 0) tmp += 360;
		return float(tmp/360.0f);	
		
	}
	float readAngleTo(){	return angleTo; 	}
	float readSampleFrom(){	
		int tmp = sampleFrom;
		tmp = tmp %360; 
		if (tmp < 0) tmp += 360;
		return float(tmp/360.0f);	
		
	}
	float getVelx() {		return velocity[0];	}
	
	int getDifx() {			return dif[0];		}
	int readChLo(){			return channelLow;	}
	int readChHi(){			return channelHigh; }
	
	bool isHeld() {			return holdVelocity;}
	bool isRecording() {	return record;		}
	
	float probeFloat(){		return floatProbe;	}
	int probeInt(){			return intProbe;	}
	
};

TrackBall tb[BALLCOUNT];

void mouseThreadFunc(int index, int fd)
{
	struct input_event ev;

	while(running.load()) {
		if(read(fd, &ev, sizeof(ev)) == sizeof(ev)) {
			auto& m = *mice[index];

			if(ev.type == EV_REL) {
				if(ev.code == REL_X) m.dx += ev.value;
				else if(ev.code == REL_Y) m.dy += ev.value;
				// else if(ev.code == REL_WHEEL) m.wheel += ev.value;
			}
			/*else if(ev.type == EV_KEY) {
				if(ev.code == BTN_LEFT) m.left = ev.value;
				else if(ev.code == BTN_RIGHT) m.right = ev.value;
			}*/
		} else {
			usleep(1000);
		}
	}
}


bool setup(BelaContext *context, void *userData)
{

	if(context->analogFrames)
		gAudioFramesPerAnalogFrame = context->audioFrames / context->analogFrames;
	
	// Setup TRACKBALL (mouse) inputs
	// should check names for any hardware setup, maybe try to sort out something automatic in the future
	std::vector<std::string> devices = {
		"/dev/input/event1",
		"/dev/input/event2",
	};

	for(size_t i = 0; i < devices.size(); ++i) {
		int fd = open(devices[i].c_str(), O_RDONLY | O_NONBLOCK);
		if(fd < 0) {
			rt_printf("Failed to open %s\n", devices[i].c_str());
			return false;
		}

		mouseFDs.push_back(fd);
		mice.emplace_back(new MouseState());
		mouseThreads.emplace_back(mouseThreadFunc, i, fd);

		rt_printf("Opened mouse %zu at %s\n", i, devices[i].c_str());
	}
	// end TRACKBALL input setup
	
		
	rt_printf("Seting Inputs\n");	
	// Set the digital pins modes, explicit for all pins for clarity.
	pinMode(context, 0, kLedPin_L_top, OUTPUT);
	pinMode(context, 0, kLedPin_L_side, OUTPUT);
	pinMode(context, 0, kLedPin_L_rec, OUTPUT);
	pinMode(context, 0, kLedPin_L_hold, OUTPUT);
	pinMode(context, 0, kButtPin_L_rec, INPUT);
	pinMode(context, 0, kButtPin_L_hold, INPUT);
	pinMode(context, 0, kButtPin_L_sample, INPUT);
	pinMode(context, 0, kLedPin_R_top, OUTPUT);
	pinMode(context, 0, kLedPin_R_side, OUTPUT);
	pinMode(context, 0, kLedPin_R_rec, OUTPUT);
	pinMode(context, 0, kLedPin_R_hold, OUTPUT);
	pinMode(context, 0, kButtPin_R_rec, INPUT); 
	pinMode(context, 0, kButtPin_R_hold, INPUT);
	pinMode(context, 0, kButtPin_R_sample, INPUT);

	pinMode(context, 0, kButtPin_bank0, INPUT);
	pinMode(context, 0, kButtPin_bank2, INPUT);
	

	scope.setup(6, context->audioSampleRate);
	
	// Setup the Biquads
	Biquad::Settings settingsHp{
			.fs = context->audioSampleRate,
			.type = Biquad::highpass,
			.cutoff = hpFreq,
			.q = hpQ,
			.peakGainDb = 0,
			};
	hpFilter[0].setup(settingsHp);
	hpFilter[1].setup(settingsHp);
	
	// Setup the Biquads
	Biquad::Settings settingsLp{
			.fs = context->audioSampleRate,
			.type = Biquad::lowpass,
			.cutoff = lpFreq,
			.q = lpQ,
			.peakGainDb = 0,
			};
	lpFilter[0].setup(settingsLp);
	lpFilter[1].setup(settingsLp);
	
	rt_printf("INITIAL SETUP-COMPLETE...\n");

	tb[0].setBuffer(3);
	tb[1].setBuffer(4);

	return true;
}

AuxiliaryTask loadTask;

std::atomic<int> loadProgress{0};		// total sample points loaded 
std::atomic<bool> loadingDone{false};
std::atomic<bool> loadingFailed{false};
bool loaderStarted = false;
bool samplesLoaded = false;
int loadCount = 0;		
int countDiv;			// number of sample points loaded between each light in sequence

void loadSamples(void*)
{
    loadCount = 0;		// total sample points loaded (local)
	rt_printf("Loading Samples\n");
	
	int frameStart = 0;
	int useChannel = 0; // Use first channel in case of multichannel samples

	for (int i = 0; i < YBUFFERNUMBER; i++){
		std::vector<std::vector<float>> sampleData;
		for (int a = 2; a <  FILEBUFFERS; a++){					// CHANGE TO A=0 IF LOADING SAMPLES ON FIRST BANK PAIR
			sampleData = AudioFileUtilities::load(gFilename[a], PLAYBUFFERSIZE, frameStart);
			for (int j = 0; j < PLAYBUFFERSIZE; j++){
				playBuffer[a][i][j] = sampleData[useChannel%sampleData.size()][j];
				loadProgress.store(loadCount++);
			}
		}
		frameStart += PLAYBUFFERSIZE;
	}
	
	rt_printf("...Loaded\n");
	samplesLoaded = true;

    loadingDone.store(true);
}


float d1Avg, d2Avg;
int lastRec = 1;
int lastBank = 0;
int last_btn[2];
int holding[2];
int clearCounter[2];
int blinkyCount = 0;

void render(BelaContext *context, void *userData)
{
	
	if (!loaderStarted){
		countDiv = (int)ceil(float(YBUFFERNUMBER * FILEBUFFERS * PLAYBUFFERSIZE) * (2.0f/3.0f) / 8);
	
		// 50 here is priority
		loadTask = Bela_createAuxiliaryTask(
	        loadSamples,
	        50,				
	        "sample-loader",
	        nullptr
	    );
	
	    Bela_scheduleAuxiliaryTask(loadTask);
	    
		loaderStarted = true;
	}
	
	if(!loadingDone.load()){

		int lights[7] = {kLedPin_L_top, kLedPin_L_side, kLedPin_L_rec, kLedPin_R_rec, kLedPin_R_side, kLedPin_R_top, kLedPin_R_hold};
		int loadCount = loadProgress.load();
		
		blinkyCount++;
		int blinkyMod = blinkyCount % 6;
		
		if (blinkyMod == 0){
			
			for (int leds = 0; leds < 6; leds++){
				digitalWrite(context, 0, lights[leds], blinkyCount/7 == 6-leds);
			}
		} else {
			
			digitalWrite(context, 0, kLedPin_L_hold, HIGH);
			for (int leds = 0; leds < 7; leds++){
				digitalWrite(context, 0, lights[leds], loadCount > countDiv*(leds+1));
			}
		}
		return;
	}
	
	bool bankChanged = false;
	
	// Toggles ON-OFF-ON
	float bankscope = 0.0f; 
	int bank = 1;
	if (digitalRead(context, 0, kButtPin_bank0) == HIGH){
		bank = 0;
		bankscope = 0.5f;
	} else if (digitalRead(context, 0, kButtPin_bank2) == HIGH){
		bank = 2;
		bankscope = -0.5f;
	} 
	int record = 1;
	float recscope = 0.0f;
	if (digitalRead(context, 0, kButtPin_L_rec) == HIGH){
		record = 0;
		recscope = 0.5f;
	} else if (digitalRead(context, 0, kButtPin_R_rec) == HIGH){
		record = 2;
		recscope = -0.5f;
	} 
	if (bank != lastBank){		//	needs record initialized for below
		if (record != 1) {		// only bother clearing record weights if recording, otherwise record off handles it

			memset(recAccum, 0, sizeof(recAccum));
			memset(recWeights, 0, sizeof(recWeights));
				
			if (record == 0) tb[0].deinitializeRecord();
			if (record == 2) tb[1].deinitializeRecord(); 
		}
		lastBank = bank;
		bankChanged = true;
	}
	if (record != lastRec){
		
		if (lastRec == 0) tb[0].deinitializeRecord();
		if (lastRec == 2) tb[1].deinitializeRecord(); 
		if (record == 1){				// don't drop those blocks unnecessarily
			memset(recAccum, 0, sizeof(recAccum));
			memset(recWeights, 0, sizeof(recWeights));
		}
		lastRec = record;
		
	}
	
	tb[0].setRecord( record == 0);
	tb[1].setRecord( record == 2);
	
	tb[0].setBuffer( bank * 2 + digitalRead(context, 0, kButtPin_L_sample) );
	tb[1].setBuffer( bank * 2 + digitalRead(context, 0, kButtPin_R_sample) );

	// Ingest toggles
	int button_hold[2];
	button_hold[0] = digitalRead(context, 0, kButtPin_L_hold);
	button_hold[1] = digitalRead(context, 0, kButtPin_R_hold);
	int hold[2];
	for (int i = 0; i<2; i++){

		if (button_hold[i] > last_btn[i]){
			hold[i] = 1;
		} else if (button_hold[i] < last_btn[i]){
			hold[i] = 0;
			holding[i] = 1 - holding[i];
		}
		last_btn[i] = button_hold[i];
		
		if (button_hold[i] != 0){
			clearCounter[i]++;
				
			if ((i == 0) && bankChanged) {
				Bela_stopAudio();			// don't know that these are needed, but seems safer
	   		    Bela_cleanupAudio();
	   		    system("halt");
			}
		} else clearCounter[i] = 0;
	}
	tb[0].setHold( holding[0]);
	tb[1].setHold( holding[1]);


	// CLEAR SAMPLES OF CURRENT BANK AND BALL'S ASSIGNED PAD	
	if (clearCounter[0] >= 500){		// 500 blocks = approx 3 seconds at 128 block size
		clearCounter[0] = 0;
		int clearBuf = bank * 2 + digitalRead(context, 0, kButtPin_L_sample);
		for (int i = 0; i < YBUFFERNUMBER; i++){
			std::fill( std::begin( playBuffer[clearBuf][i] ), std::end( playBuffer[clearBuf][i] ), 0 );
		}
	}
		
	if (clearCounter[1] >= 500){		// 500 blocks = approx 3 seconds at 128 block size
		clearCounter[1] = 0;
		int clearBuf = bank * 2 + digitalRead(context, 0, kButtPin_R_sample);
		for (int i = 0; i < YBUFFERNUMBER; i++){
			std::fill( std::begin( playBuffer[clearBuf][i] ), std::end( playBuffer[clearBuf][i] ), 0 );
		}
	}


	// Ingest dIals
	float inThru = analogRead(context, 0, knob_inThru) / 0.83;		// current 10k pots scale 0.0004 - 0.8297 about
	inThru *= inThru; // more natural?, try with levels below as well
	float lvl[2];
	
	lvl[0] = analogRead(context, 0, knob_lvlL) / 0.83;	
	lvl[1] = analogRead(context, 0, knob_lvlR) / 0.83;
	
	float headOff = analogRead(context, 0, knob_headOff) / 0.83;
	tb[0].setHeadOffset(headOff);
	tb[1].setHeadOffset(headOff);


	digitalWrite(context, 0, kLedPin_L_rec, record == 0);
	digitalWrite(context, 0, kLedPin_R_rec, record == 2);
	digitalWrite(context, 0, kLedPin_L_hold, holding[0]);
	digitalWrite(context, 0, kLedPin_R_hold, holding[1]);
// ______________________________________________________________
// --------------AUDIO LOOOOP -----------------------------------
// _____________________________________________________________
	for(unsigned int n=0; n<context->digitalFrames; n++){
		
		float outs[] = {0.0,0.0};

		// GET TRACKBALL OUTPUTS 
		for(size_t i = 0; i < BALLCOUNT; ++i) {
			auto& m = *mice[i];
			
			tb[i].ingestX(m.dx.load());
			tb[i].ingestY(m.dy.load());

		}
		
		// AUDIO INPUT ... ADD TO RECORD BUFFER IF RECORDING
		float audioIn = audioRead(context, n, 0); // left channel mono

		if ( context->audioFramesElapsed + n - lastTime >= sumFrames){
			
			lastTime = context->audioFramesElapsed;
			
			for (int i = 0; i < BALLCOUNT; i++){
				tb[i].update();
			}
			
			// rt_printf("channel1: %d \tchannel2: %d \t\n", tb[1].readChLo(), tb[1].readChHi());
		
		}
		
		double blend = double(context->audioFramesElapsed + n - lastTime) / (double)sumFrames;

		float d = 0.0; // monitor number of samples are being stretch into a recording

		for (int i = 0; i < BALLCOUNT; i++){
			outs[i] = tb[i].computeAudio(playBuffer, blend);	// Must be before record to colculate channel
			outs[i] *= lvl[i];
			
			outs[i] = hpFilter[i].process(outs[i]); // with this kind of audio, sub-bass can get wild.
			outs[i] = lpFilter[i].process(outs[i]); // and for the other end of this nonsense.
			outs[i] += audioIn * inThru * .6;
			
			double nNormalize = (double(n) / double(context->digitalFrames));
			if (tb[i].isRecording()) d = tb[i].recAudioSmooth(playBuffer, blend, nNormalize, audioIn);
		}
		
		audioWrite(context, n, 0, outs[0]);
		audioWrite(context, n, 1, outs[1]);
		
		// scope.log(tb[0].recProbeX, tb[0].recProbeY, outs[0], outs[1], bankscope, recscope); // tb[1].readAngleFrom(), tb[1].readSampleFrom(), tb[1].readYNorm(), 0.0f); 
		
		// SET LEDs 
		// Read the digital input
		// WORKS ONLY ON BLOCK SIZE 128 and BELOW???
		// TESTED WORKING BLOCKSIZE FOR REST OF CODE WAS 1024, check function
		//int status = digitalRead(context, n, kButtonPin);
		// https://forum.bela.io/d/824-pwm-on-led-with-puredata/3
		// 1) Electrical connections to LED's : Return path to a digital ground pin. Do not share the LED ground with audio ground.
		// 2) Pull down LED's to turn them off (3V3->LED->IO_PIN), and make your 3V3 feed by using a 10-ohm resistor into a >470uF capacitor to ground. 
		//		The capacitor in the mix will help slow down the edge rate on the circulating currents out of 3V3. The capacitors still need to be returned to a digital ground pin and kept away from audio grounds, but at least this lets you filter the 3V3.
		// 3) Programming: Stagger the pulses so they don't all change state simultaneously. 
		//		Make each output channel start its pulse at a different time so they don't all switch on or off together.
		// 4) Programming part 2: If there is still noise then you can de-correlated it to make it more like white noise rather than a dominant irritating tone (pulse density modulation). 
		
		
		float noise = (float)rand() / (float)RAND_MAX; // Noise instead of PWM, see point 4. maybe redo for each pin to desync.
		noise = 1 - noise;
		noise *= noise;
		noise = 1 - noise;
		if(tb[1].readSampleFrom() >= noise) {
			digitalWriteOnce(context, n, kLedPin_R_top, HIGH);
		}
		else {
			digitalWriteOnce(context, n, kLedPin_R_top, LOW);
		}
		
		// noise = (float)rand() / (float)RAND_MAX; 
		if(tb[1].readAngleFrom() >= noise) {
			digitalWriteOnce(context, n, kLedPin_R_side, HIGH);
		}
		else {
			digitalWriteOnce(context, n, kLedPin_R_side, LOW);
		}
		
		// noise = (float)rand() / (float)RAND_MAX; 
		if(tb[0].readSampleFrom() >= noise) {
			digitalWriteOnce(context, n, kLedPin_L_top, HIGH);
		}
		else {
			digitalWriteOnce(context, n, kLedPin_L_top, LOW);
		}
		
		// noise = (float)rand() / (float)RAND_MAX; 
		if(tb[0].readAngleFrom() >= noise) {
			digitalWriteOnce(context, n, kLedPin_L_side, HIGH);
		}
		else {
			digitalWriteOnce(context, n, kLedPin_L_side, LOW);
		}
		
	}
	
}

void cleanup(BelaContext *context, void *userData)
{
}
