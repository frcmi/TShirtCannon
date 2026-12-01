// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import org.littletonrobotics.junction.LoggedRobot;


import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ColorFlowAnimation;
import com.ctre.phoenix6.controls.FireAnimation;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.TwinkleAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.signals.StripTypeValue;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends LoggedRobot {
  private static final String kDefaultAuto = "Default";
  private static final String kCustomAuto = "My Auto";
  private String m_autoSelected;
  private final SendableChooser<String> m_chooser = new SendableChooser<>();
  private final SparkMax leftLeader = new SparkMax(9, MotorType.kBrushless);
  private final SparkMax leftFollower = new SparkMax(14, MotorType.kBrushless);
  private final SparkMax rightLeader = new SparkMax(11, MotorType.kBrushless);
  private final SparkMax rightFollower = new SparkMax(13, MotorType.kBrushless);
  private final DifferentialDrive the_Drive = new DifferentialDrive(leftLeader, rightLeader);
  
  private final SparkMaxConfig driveConfig = new SparkMaxConfig();
  private final XboxController controller = new XboxController(0);
  private final TalonFX pivotMotor = new TalonFX(15);
  private final TalonFXConfiguration talonFXConfigs = new TalonFXConfiguration()
    .withMotorOutput(
      new MotorOutputConfigs()
        .withNeutralMode(NeutralModeValue.Brake)
        .withInverted(InvertedValue.Clockwise_Positive)
      )
    .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(90));
  private Slot0Configs slot0Configs = talonFXConfigs.Slot0
    .withKG(0.23)
    //.withKS(0.23)
    .withKP(10)
    .withKD(1)
    .withGravityType(GravityTypeValue.Arm_Cosine)
    .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);

  // private Slot1Configs slot1Configs = talonFXConfigs.Slot1
  //   .withKG(0.23)
  //   .withKS(0.23)
  //   .withKP(1.8)
  //   .withKD(0.1)
  //   .withGravityType(GravityTypeValue.Arm_Cosine)
  //   .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
  private final PositionVoltage positionVoltage = new PositionVoltage(0.0).withSlot(0);
  //private final PositionVoltage m_requestLoaded = new PositionVoltage(0.0).withSlot(0);
  //private final PositionVoltage m_requestUnloaded = new PositionVoltage(0.0).withSlot(1);

  private final double angle1 = -0.05; // Be careful, motor will go straight here on enable
  private final double angle2 = -0.045;
  private final double angle3 = -0.008;
  private final double angle4 = 0;

  private double setpoint = angle1;
  private double driveDivisor = 1.0;

  private SparkMax m_shooterMotor1 = new SparkMax(1, MotorType.kBrushed);
  private SparkMax m_shooterMotor2 = new SparkMax(2, MotorType.kBrushed);
  private SparkMax m_shooterMotor3 = new SparkMax(3, MotorType.kBrushed);
  private SparkMax m_shooterMotor4 = new SparkMax(4, MotorType.kBrushed);

  Compressor compressor = new Compressor(PneumaticsModuleType.CTREPCM);


  private final CANdle leds = new CANdle(12);
  private final CANdleConfiguration configled = new CANdleConfiguration();
  
    public Robot() {
      m_chooser.setDefaultOption("Default Auto", kDefaultAuto);
      m_chooser.addOption("My Auto", kCustomAuto);
      SmartDashboard.putData("Auto choices", m_chooser);
  
      driveConfig.smartCurrentLimit(60);
      driveConfig.voltageCompensation(12);
  
      driveConfig.follow(leftLeader);
      leftFollower.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  
      driveConfig.follow(rightLeader);
      rightFollower.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  
      driveConfig.disableFollowerMode();
      rightLeader.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      driveConfig.inverted(true);
      leftLeader.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      configled.LED.StripType = StripTypeValue.RGB;
      configled.LED.BrightnessScalar = 1;
      
      pivotMotor.getConfigurator().apply(talonFXConfigs.withSlot0(slot0Configs));
      //pivotMotor.getConfigurator().apply(slot0Configs);
      //pivotMotor.getConfigurator().apply(slot1Configs);

    }
  
    /**
     * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
     * that you want ran during disabled, autonomous, teleoperated and test.
     *
     * <p>This runs after the mode specific periodic functions, but before LiveWindow and
     * SmartDashboard integrated updating.
     */
    @Override
    public void robotPeriodic() {
    }
  
    /**
     * This autonomous (along with the chooser code above) shows how to select between different
     * autonomous modes using the dashboard. The sendable chooser code works with the Java
     * SmartDashboard. If you prefer the LabVIEW Dashboard, remove all of the chooser code and
     * uncomment the getString line to get the auto name from the text box below the Gyro
     *
     * <p>You can add additional auto modes by adding additional comparisons to the switch structure
     * below with additional strings. If using the SendableChooser make sure to add them to the
     * chooser code above as well.
     */
    @Override
    public void autonomousInit() {
      m_autoSelected = m_chooser.getSelected();
      // m_autoSelected = SmartDashboard.getString("Auto Selector", kDefaultAuto);
      System.out.println("Auto selected: " + m_autoSelected);
    }
  
    /** This function is called periodically during autonomous. */
    @Override
    public void autonomousPeriodic() {
      switch (m_autoSelected) {
        case kCustomAuto:
          // Put custom auto code here
          break;
        case kDefaultAuto:
        default:
          // Put default auto code here
          the_Drive.tankDrive(1.0, 1.0);
          break;
      }
      
    }
  
    /** This function is called once when teleop is enabled. */
    @Override
    public void teleopInit() {
      leds.setControl(new ColorFlowAnimation(8, 19+8).withColor(new RGBWColor(255, 0, 0)));
      pivotMotor.setPosition(0);
    }
  
    //PositionVoltage currentCommand = m_requestLoaded;

    /** This function is called periodically during operator control. */
    @Override
    public void teleopPeriodic() {
      // if we need to change the speed for whatever reason, update this variable
      /** if(controller.getLeftBumperButton()){
        driveDivisor = 2.0;
      } else {
        driveDivisor = 4.0;
      } */
       System.out.println(controller.getPOV());
       System.out.println(setpoint);

      boolean rightBumper = controller.getRightBumperButton();
      boolean rightTrigger = controller.getRightTriggerAxis() > 0.2;
   
      if (rightBumper || rightTrigger) {
        if(controller.getPOV() == 0){
          setpoint = angle1;
        }
        if(controller.getPOV() == 90){
          setpoint = angle2;
        }
        if(controller.getPOV() == 180){
          setpoint = angle3;
        }
        if(controller.getPOV() == 270){
          setpoint = angle4;
        }

        //currentCommand = m_requestLoaded;

        // if (rightBumper) {
        //   currentCommand = m_requestLoaded;
        // } else {
        //   currentCommand = m_requestUnloaded;
        // }
      }
      
      
      if(controller.getXButton() && controller.getLeftBumperButton()) {
        m_shooterMotor4.setVoltage(12);
      } else {
        m_shooterMotor4.setVoltage(0);
      }
      if(controller.getYButton() && controller.getLeftBumperButton()) {
        m_shooterMotor2.setVoltage(12);
      } else {
        m_shooterMotor2.setVoltage(0);
      }
      if(controller.getBButton() && controller.getLeftBumperButton()) {
        m_shooterMotor3.setVoltage(12);
      } else {
        m_shooterMotor3.setVoltage(0);
      }
      if(controller.getAButton() && controller.getLeftBumperButton()){
        m_shooterMotor1.setVoltage(12);
      } else {
        m_shooterMotor1.setVoltage(0);
      }
      if (controller.getStartButton()) {
        pivotMotor.setPosition(Rotations.of(-0.01));

      }
      
      pivotMotor.setControl(positionVoltage.withPosition(setpoint));

      // if (controller.getLeftTriggerAxis() > 0.2) {
      //   compressor.enableDigital();
      // } else {
      //   compressor.disable();
      // }
      
      the_Drive.arcadeDrive(controller.getLeftY()/driveDivisor, controller.getRightX()/driveDivisor);
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
    leds.setControl(new SolidColor(8, 19+8).withColor(new RGBWColor(255, 0, 0)));
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {}

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {}

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {}
}
