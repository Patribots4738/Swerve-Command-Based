package frc.robot.util.custom;

/**
 * PID constants used to create PID controllers This class is special becuase of its overloaded
 * constructors It just helps keep everything organized
 */
public class GainConstants {

	private double P;
	private double I;
	private double D;
	private double S;
	private double V;
	private double G;

	public GainConstants() {
		this(0, 0, 0, 0, 0, 0);
	}

	public GainConstants(double P, double I, double D) {
		this(P, I, D, 0, 0, 0);
	}

	public GainConstants(double P, double I, double D, double S, double V, double G) {
		this.P = P;
		this.I = I;
		this.D = D;
		this.S = S;
		this.V = V;
		this.G = G;
	}

	public double getP() {
		return P;
	}

	public double getI() {
		return I;
	}

	public double getD() {
		return D;
	}

	public double getS() {
		return S;
	}

	public double getV() {
		return V;
	}

	public double getG() {
		return G;
	}

	public GainConstants withP(double P) {
		this.P = P;
		return this;
	}

	public GainConstants withI(double I) {
		this.I = I;
		return this;
	}

	public GainConstants withD(double D) {
		this.D = D;
		return this;
	}

	public GainConstants withS(double S) {
		this.S = S;
		return this;
	}

	public GainConstants withV(double V) {
		this.V = V;
		return this;
	}

	public GainConstants withG(double G) {
		this.G = G;
		return this;
	}

	public GainConstants withGains(double P, double I, double D, double S, double V, double G) {
		this.P = P;
		this.I = I;
		this.D = D;
		this.S = S;
		this.V = V;
		this.G = G;
		return this;
	}

	public GainConstants withPID(double P, double I, double D) {
		this.P = P;
		this.I = I;
		this.D = D;
		return this;
	}
}
