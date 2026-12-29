package lab;

import bench.*;
import com.qualcomm.robotcore.hardware.*;
import java.util.*;

/**
 * Races ways of reading and holding the shooter wheel's speed, on the same pretend shooter.
 * Truth is known here, so "how wrong is it when the ball gets there" can be measured.
 */
public final class ShooterRace {
    // ---------- ways of reading the speed ----------
    interface Reader { double read(double ticks, double tps, double volts, double t); void name(String[] n); }
    static final double TPR = 28;

    static class Raw implements Reader { public double read(double k, double v, double u, double t){ return v/TPR*60; } public void name(String[] n){n[0]="hub speed";} }
    static class Ema implements Reader { double f; final double a; Ema(double a){this.a=a;} public double read(double k,double v,double u,double t){ f+=a*(v/TPR*60-f); return f;} public void name(String[] n){n[0]="hub speed smoothed "+a;} }
    /** Guess with the motor's own numbers, compare with where the encoder is, correct. */
    static class Observer implements Reader {
        final double tau, kS, kV, kA; double w, pos, d, last=-1; boolean on;
        Observer(double tau,double kS,double kV,double kA){this.tau=tau;this.kS=kS;this.kV=kV;this.kA=kA;}
        public double read(double k,double v,double u,double t){
            if(!on){on=true;pos=k;w=v/TPR*60;last=t;return w;}
            double dt=t-last; last=t; if(dt<=0) return w;
            double acc=(u-kS*Math.signum(w)-kV*w)/kA + d;
            double w0=w; w+=acc*dt; pos+=(w0+w)/2/60*TPR*dt;
            double e=k+0.5-pos, b=Math.exp(-dt/tau);
            double g=1-b*b*b, h=1.5*(1-b)*(1-b)*(1+b), q=(1-b)*(1-b)*(1-b);
            pos+=g*e; w+=h*e/dt/TPR*60; d+=q*2/2*e/dt/dt/TPR*60;
            return w;
        }
        public void name(String[] n){n[0]=String.format("guess-and-correct %.0f ms",tau*1000);}
    }

    // ---------- ways of choosing the power ----------
    interface Holder { double power(double target,double rpm,double volts,double t,double dt); String name(); }

    static double clamp(double v){ return Math.max(0,Math.min(1,v)); }

    public static final class Rig {
        World w=new World(); FakeHub hub=new FakeHub(w); FakeMotor.Spin wheel; FakeMotor m; Random r;
        double kS,kV,kA;
        Rig(double J,int motors,double volts,long seed){
            r=PretendRobot.random(seed); w.battery.restVolts=volts; w.battery.baseAmps=6;
            wheel=new FakeMotor.Spin(J,0.006,1.2e-5);
            MotorSpec s=MotorSpec.goBilda(1);
            m=new FakeMotor(hub,"shooter",s,wheel,1);
            if(motors==2){ FakeMotor b=new FakeMotor(hub,"shooter2",s,wheel,1); b.drivesLoad=false; m.partner=b; second=b; }
            hub.caching="MANUAL"; m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            // true model numbers in volts per RPM of the wheel
            double rpmToRad=2*Math.PI/60;
            kS=0.006*s.ohms/s.kt/motors; kV=(s.ke+1.2e-5*s.ohms/s.kt/motors)*rpmToRad; kA=J*s.ohms/s.kt/motors*rpmToRad;
        }
        FakeMotor second;
        void set(double p){ if(Math.abs(p-m.power)>0.004||p==0||p==1) m.setPower(p); if(second!=null&&Math.abs(p-second.power)>0.004) second.setPower(p); }
        double rpm(){ return wheel.w*60/(2*Math.PI); }
        double[] ballStart=new double[8]; 
        /** takes `joules` out of the wheel over `ms`. */
        World.Thing ball;
        List<double[]> balls=new ArrayList<>(); // start, dur, joules
        void addBalls(){ ball=dt->{ double nm=0; for(double[] b:balls) if(w.t>=b[0]&&w.t<b[0]+b[1]) nm+= b[2]/b[1]/Math.max(20,wheel.w); wheel.extraNm=nm; }; w.things.add(0,ball); }
    }

    static final class Score { double spin,over,sd,err1,errRest,back,worst; int n; }

    static Score run(double J,int motors,double volts,Reader rd,Holder h,double target,double[] gaps,double joules,double loopMs,long seed){
        Rig g=new Rig(J,motors,volts,seed); g.addBalls();
        Score s=new Score(); double t0=0,last=0,settled=-1; double u=0; double end=9; boolean loaded=false; List<Double> hold=new ArrayList<>();
        double power=0; double vb=volts; int loop=0; double[] errs=new double[gaps.length+1]; Arrays.fill(errs,Double.NaN);
        double fireAt=1e9; double firstStable=-1; double back=-1; double lastBall=0;
        while(g.w.t<end){
            g.hub.clear(); double k=g.m.getCurrentPosition(), v=g.m.getVelocity(); double t=g.w.t;
            if(loop++%8==0){ g.hub.command(); vb=g.w.battery.volts; }
            double rpm=rd.read(k,v,power*vb,t); double dt=Math.max(0.001,t-last); last=t;
            power=clamp(h.power(target,rpm,vb,t,dt)); if(Double.isNaN(power)) power=0;
            g.set(power);
            double before=g.w.t; g.w.advance(Math.max(0.0005,(loopMs/1000)-(g.w.t-t)+g.r.nextGaussian()*0.0008));
            double real=g.rpm();
            if(settled<0){ if(Math.abs(real-target)<target*0.01){ if(firstStable<0) firstStable=g.w.t; if(g.w.t-firstStable>0.25){ settled=firstStable; fireAt=g.w.t+1.5; double tt=fireAt; g.balls.add(new double[]{tt,0.030,joules*(1+0.05*g.r.nextGaussian())}); for(double gp:gaps){ tt+=gp; g.balls.add(new double[]{tt,0.030,joules*(1+0.05*g.r.nextGaussian())}); } lastBall=tt; end=tt+2.5; } } else firstStable=-1; if(g.w.t<8) s.over=Math.max(s.over,real-target);}
            else if(g.w.t<fireAt){ hold.add(real-target); s.over=Math.max(s.over,real-target);}
            for(int i=0;i<g.balls.size();i++) if(Double.isNaN(errs[i])&&g.w.t>=g.balls.get(i)[0]) errs[i]=real-target;
            if(settled>0&&g.w.t>lastBall+0.03&&back<0&&Math.abs(real-target)<target*0.01) back=g.w.t-lastBall;
        }
        s.spin=settled<0?99:settled; double m=0; for(double x:hold) m+=x; m/=Math.max(1,hold.size()); double q=0; for(double x:hold) q+=x*x; s.sd=Math.sqrt(q/Math.max(1,hold.size()));
        s.err1=errs[0]; for(int i=1;i<errs.length;i++){ s.errRest+=Math.abs(errs[i])/(errs.length-1); s.worst=Math.max(s.worst,Math.abs(errs[i])); } s.back=back<0?9.9:back; return s;
    }

    public static void main(String[] a){
        double target=3000;
        for(double[] rig:new double[][]{{2.5e-4,1},{5e-4,1},{5e-4,2},{1.2e-3,2}}) for(double volts:new double[]{13.2,11.8}){
            double J=rig[0]; int mot=(int)rig[1]; Rig g=new Rig(J,mot,volts,1);
            System.out.printf("%n== wheel inertia %.1e, %d motor(s), battery %.1f V  | true kS %.3f kV %.6f kA %.6f%n",J,mot,volts,g.kS,g.kV,g.kA);
            System.out.printf("%-58s %6s %6s %6s %7s %7s %7s %6s%n","method","spin s","over","wobble","ball 1","balls2-4","worst","back s");
            final double kS=g.kS,kV=g.kV,kA=g.kA;
            double off=1.06; // our numbers are never perfect: 6% wrong on purpose
            List<Object[]> tests=new ArrayList<>();
            tests.add(new Object[]{"plain power (what TeleOp did last season)",new Raw(),(H)(tg,r,v,t,dt)->kV*tg/12.6});
            tests.add(new Object[]{"last season's formula, kP 0.004",new Ema(0.7),(H)(tg,r,v,t,dt)->(0.3+0.0019*tg+0.004*(tg-r))/v});
            for(double kp:new double[]{0.004,0.01,0.02,0.05}){ final double p=kp; tests.add(new Object[]{"feedforward + kP "+kp,new Ema(0.7),(H)(tg,r,v,t,dt)->(kS+kV*off*tg+p*(tg-r))/v}); }
            for(double tau:new double[]{0.010,0.020,0.035}) for(double kp:new double[]{0.01,0.02,0.05}){ final double p=kp; tests.add(new Object[]{"feedforward + kP "+kp,new Observer(tau,kS,kV*off,kA*0.9),(H)(tg,r,v,t,dt)->(kS+kV*off*tg+p*(tg-r))/v}); }
            tests.add(new Object[]{"full power until there",new Ema(0.7),(H)(tg,r,v,t,dt)->r<tg?1:0});
            for(Object[] x:tests){
                Score s=new Score(); int N=12; for(int i=0;i<N;i++){ Reader rd=fresh((Reader)x[1]); H h=(H)x[2]; Score o=run(J,mot,volts,rd,new Holder(){public double power(double tg,double r,double v,double t,double dt){return h.p(tg,r,v,t,dt);}public String name(){return "";}},target,new double[]{0.15,0.15,0.15},1.1,10,i+1); s.spin+=o.spin/N;s.over+=o.over/N;s.sd+=o.sd/N;s.err1+=Math.abs(o.err1)/N;s.errRest+=o.errRest/N;s.worst=Math.max(s.worst,o.worst);s.back+=o.back/N; }
                String[] n=new String[1]; ((Reader)x[1]).name(n);
                System.out.printf("%-58s %6.2f %6.0f %6.1f %7.0f %7.0f %7.0f %6.2f%n",x[0]+" / "+n[0],s.spin,s.over,s.sd,s.err1,s.errRest,s.worst,s.back);
            }
        }
    }
    interface H { double p(double tg,double r,double v,double t,double dt); }
    static Reader fresh(Reader r){ if(r instanceof Observer){Observer o=(Observer)r;return new Observer(o.tau,o.kS,o.kV,o.kA);} if(r instanceof Ema) return new Ema(((Ema)r).a); return new Raw(); }
}
