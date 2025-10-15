package frc.robot.utils.leds;

import java.util.List;

public class LEDConstants {
	// Using doubles to prevent integer division
	public static double
	// The physical port where the LED strip is plugged in
	ledPort = 0,
			// The number of LEDs in the PANELS (if there are multiple, they are daisy
			// chained and MUST be the same dimensions)
			ledColsInFrame = 16, ledRowsInFrame = 32, ledColsPerPanel = 16, ledRowsPerPanel = 16,
			// amount of LEDs in the light trip
			ledBufferLength = 512;
	public static int[] bufferCutoffs = new int[] { }; // The index of the first LED in each section, BESIDES the
															// first section
	public static boolean[] sectionIsPanel = new boolean[] { true }; // Whether the section is a panel or a strip
	public static int[] noteRGB = new int[] { 255, 55, 10
	}, redRGB = new int[] { 255, 0, 0
	}, blueRGB = new int[] { 0, 0, 255
	}, greenRGB = new int[] { 0, 255, 0
	}, pinkRGB = new int[] { 255, 192, 203
	}, goldRGB = new int[] { 255, 215, 0
	}, disabledRGB = new int[] { 0, 0, 0
	}, whiteRGB = new int[] { 255, 255, 255
	};

	public enum LEDStates {
		OFF, DEBUG_PIXEL, SOLID_COLOR, RAINBOW, BLINK, PROGRESS, SINE_WAVE, WAVE2, BREATHING, GIF, FIRE, TEXT, STEPS
	}

	public enum PanelOrientation {
		TOP_RIGHT, TOP_LEFT, BOTTOM_RIGHT, BOTTOM_LEFT
	}

	public static PanelOrientation panelOrientation = PanelOrientation.BOTTOM_LEFT; // The orientation of ALL panels
																					// (MUST be same)
	// String constants
	public static String[] phrases = new String[] {
			"TOUCHDOWN", "GO PENN", "WIN!"
	};
	// Wave constants
	public static double waveExponent = .5;

	public enum ImageStates {
		American_Sign_Company("American_Sign_Company", true),
		American_Technologies("American_Technologies",true),
		BAE_Technologies("BAE_Technologies",true),
		Complexus_Medical("Complexus_Medical",true),
		Crowe_Real_Estate("Crowe_Real_Estate",true),
		Daman("Daman",true),
		FIRST("FIRST",true),
		FirstSource("FirstSource",true),
		Gurley_Leep("GurleyLeep",true),
		Liaert("Liaert",true),
		Ppg("ppg",true),
		Schafer("Schafer",true),
		South_Bend_Cubs("South_Bend_Cubs",true),
		Sponsor_Logo("Sponsor_Logo",true),
		Steel_Warehouse("Steel_Warehouse",true),
		Transhield("Transhield",true),
		Number135("Number135", true),
		Number328("Number328", true),
		Blue_Alliance("Blue_Alliance", true),
		Blue_Ground_Algae("Blue_Ground_Algae", false),
		Blue_Hang("Blue_Hang", false),
		Coral_Have("Coral_Have", false),
		Coral_Want("Coral_Want", true),
		Error("Error", true),
		High_Speed_Blue("High_Speed_Blue", true),
		High_Speed_Red("High_Speed_Red", true),
		L2("L2", true),
		L3("L3", true),
		L4("L4", true),
		Logo("Logo", false),
		Processor("Processor", false),
		Red_Alliance("Red_Alliance", true),
		Red_Ground_Algae("Red_Ground_Algae", false),
		Red_Hang("Red_Hang", true),
		Reef_Algae("Reef_Algae", false),
		Robot_Off("Robot_Off", true),
		Robot_On("Robot_On", true),
		Score_Coral("Score_Coral", false);
	
		private final String name;
		private final boolean override;
	
		ImageStates(String name, boolean override) {
			this.name = name;
			this.override = override;
		}
	
		public String getName() {
			return name;
		}
	
		public boolean isOverride() {
			return override;
		}
	}

	public static List<String> imageList = List.of(ImageStates.American_Sign_Company.name(),
	ImageStates.American_Technologies.name(),
	ImageStates.BAE_Technologies.name(),
	ImageStates.Complexus_Medical.name(),
	ImageStates.Crowe_Real_Estate.name(),
	ImageStates.Daman.name(),
	ImageStates.FIRST.name(),
	ImageStates.FirstSource.name(),
	ImageStates.Gurley_Leep.name(),
	ImageStates.Liaert.name(),
	ImageStates.Ppg.name(),
	ImageStates.Schafer.name(),
	ImageStates.South_Bend_Cubs.name(),
	ImageStates.Sponsor_Logo.name(),
	ImageStates.Steel_Warehouse.name(),
	ImageStates.Transhield.name(),
	ImageStates.Number135.name(),
			ImageStates.Number328.name(), ImageStates.Blue_Alliance.name(),
			ImageStates.Blue_Ground_Algae.name(), ImageStates.Blue_Hang.name(), ImageStates.Coral_Have.name(),
			ImageStates.Coral_Want.name(), ImageStates.Error.name(), ImageStates.High_Speed_Blue.name(),
			ImageStates.High_Speed_Red.name(), ImageStates.L2.name(), ImageStates.L3.name(), ImageStates.L4.name(),
			ImageStates.Logo.name(), ImageStates.Processor.name(), ImageStates.Red_Alliance.name(),
			ImageStates.Red_Ground_Algae.name(), ImageStates.Red_Hang.name(), ImageStates.Reef_Algae.name(),
			ImageStates.Robot_Off.name(), ImageStates.Robot_On.name(), ImageStates.Score_Coral.name());
	// MUST MATCH ORDER IN IMAGESTATES ENUM
	public static List<List<byte[][]>> imageLedStates; // preprocessed on boot
}
