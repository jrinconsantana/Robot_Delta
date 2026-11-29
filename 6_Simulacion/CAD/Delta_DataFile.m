% Simscape(TM) Multibody(TM) version: 25.2

% This is a model data file derived from a Simscape Multibody Import XML file using the smimport function.
% The data in this file sets the block parameter values in an imported Simscape Multibody model.
% For more information on this file, see the smimport function help page in the Simscape Multibody documentation.
% You can modify numerical values, but avoid any other changes to this file.
% Do not add code to this file. Do not edit the physical units shown in comments.

%%%VariableName:smiData


%============= RigidTransform =============%

%Initialize the RigidTransform structure array by filling in null values.
smiData.RigidTransform(31).translation = [0.0 0.0 0.0];
smiData.RigidTransform(31).angle = 0.0;
smiData.RigidTransform(31).axis = [0.0 0.0 0.0];
smiData.RigidTransform(31).ID = "";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(1).translation = [150 -40 0];  % mm
smiData.RigidTransform(1).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(1).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(1).ID = "B[Base-1:-:Brazo-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(2).translation = [-124.99999999999997 -1.4210854715202004e-14 -40.000000000000007];  % mm
smiData.RigidTransform(2).angle = 1.5700924586837752e-16;  % rad
smiData.RigidTransform(2).axis = [0.97565267243554188 -0.21932136870215177 -1.6798535362770628e-17];
smiData.RigidTransform(2).ID = "F[Base-1:-:Brazo-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(3).translation = [125.00000000000006 0 -30];  % mm
smiData.RigidTransform(3).angle = 0;  % rad
smiData.RigidTransform(3).axis = [0 0 0];
smiData.RigidTransform(3).ID = "B[Brazo-1:-:Cruceta-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(4).translation = [-30.000000000000007 -5.3290705182007514e-14 2.3092638912203256e-14];  % mm
smiData.RigidTransform(4).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(4).axis = [0.57735026918962584 0.57735026918962584 0.57735026918962562];
smiData.RigidTransform(4).ID = "F[Brazo-1:-:Cruceta-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(5).translation = [-40.358983848622422 149.9038105676658 0];  % mm
smiData.RigidTransform(5).angle = 2.4188584057763776;  % rad
smiData.RigidTransform(5).axis = [-0.37796447300922736 -0.65465367070797709 0.65465367070797709];
smiData.RigidTransform(5).ID = "B[Base-1:-:Brazo-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(6).translation = [-125 -1.4210854715202004e-14 -39.999999999999979];  % mm
smiData.RigidTransform(6).angle = 1.1102230246251565e-16;  % rad
smiData.RigidTransform(6).axis = [0.21932136870215199 0.97565267243554188 1.1878358269017141e-17];
smiData.RigidTransform(6).ID = "F[Base-1:-:Brazo-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(7).translation = [125.00000000000006 0 -30.000000000000039];  % mm
smiData.RigidTransform(7).angle = 1.1102230246251563e-16;  % rad
smiData.RigidTransform(7).axis = [-0 -1 0];
smiData.RigidTransform(7).ID = "B[Brazo-2:-:Cruceta-3]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(8).translation = [-30.000000000000043 -5.1514348342607263e-14 1.9539925233402755e-14];  % mm
smiData.RigidTransform(8).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(8).axis = [0.57735026918962562 0.57735026918962584 0.57735026918962595];
smiData.RigidTransform(8).ID = "F[Brazo-2:-:Cruceta-3]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(9).translation = [-109.64101615137761 -109.90381056766574 0];  % mm
smiData.RigidTransform(9).angle = 1.8234765819369751;  % rad
smiData.RigidTransform(9).axis = [0.7745966692414834 0.44721359549995782 0.44721359549995782];
smiData.RigidTransform(9).ID = "B[Base-1:-:Brazo-3]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(10).translation = [-125.00000000000003 -1.4210854715202004e-14 -39.999999999999993];  % mm
smiData.RigidTransform(10).angle = 2.2887833992611187e-16;  % rad
smiData.RigidTransform(10).axis = [-0.4494035116955245 -0.89332887766809066 4.5943336786813594e-17];
smiData.RigidTransform(10).ID = "F[Base-1:-:Brazo-3]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(11).translation = [125.00000000000011 0 -29.999999999999986];  % mm
smiData.RigidTransform(11).angle = 0;  % rad
smiData.RigidTransform(11).axis = [0 0 0];
smiData.RigidTransform(11).ID = "B[Brazo-3:-:Cruceta-5]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(12).translation = [-30.000000000000046 -1.1013412404281553e-13 2.9309887850104133e-14];  % mm
smiData.RigidTransform(12).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(12).axis = [0.57735026918962573 0.57735026918962584 0.57735026918962573];
smiData.RigidTransform(12).ID = "F[Brazo-3:-:Cruceta-5]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(13).translation = [0 -20.000000000000075 0];  % mm
smiData.RigidTransform(13).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(13).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(13).ID = "B[Cruceta-1:-:Antebrazo-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(14).translation = [-275 -20.000000000000057 -2.8421709430404007e-14];  % mm
smiData.RigidTransform(14).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(14).axis = [-0.57735026918962584 -0.57735026918962573 -0.57735026918962573];
smiData.RigidTransform(14).ID = "F[Cruceta-1:-:Antebrazo-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(15).translation = [274.99999999999989 -19.999999999999961 0];  % mm
smiData.RigidTransform(15).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(15).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(15).ID = "B[Antebrazo-1:-:Cruceta-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(16).translation = [1.0658141036401503e-14 -20.000000000000011 1.1546319456101628e-13];  % mm
smiData.RigidTransform(16).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(16).axis = [-0.57735026918962573 -0.57735026918962573 -0.57735026918962584];
smiData.RigidTransform(16).ID = "F[Antebrazo-1:-:Cruceta-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(17).translation = [0 -20.000000000000075 0];  % mm
smiData.RigidTransform(17).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(17).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(17).ID = "B[Cruceta-3:-:Antebrazo-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(18).translation = [-275.00000000000006 -20.000000000000142 -2.8421709430404007e-14];  % mm
smiData.RigidTransform(18).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(18).axis = [-0.57735026918962573 -0.57735026918962584 -0.57735026918962573];
smiData.RigidTransform(18).ID = "F[Cruceta-3:-:Antebrazo-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(19).translation = [274.99999999999989 -19.999999999999961 0];  % mm
smiData.RigidTransform(19).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(19).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(19).ID = "B[Antebrazo-2:-:Cruceta-4]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(20).translation = [7.638334409421077e-14 -20 1.0480505352461478e-13];  % mm
smiData.RigidTransform(20).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(20).axis = [-0.57735026918962584 -0.57735026918962573 -0.57735026918962573];
smiData.RigidTransform(20).ID = "F[Antebrazo-2:-:Cruceta-4]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(21).translation = [0 -20.000000000000075 0];  % mm
smiData.RigidTransform(21).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(21).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(21).ID = "B[Cruceta-5:-:Antebrazo-3]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(22).translation = [-275.00000000000011 -20.000000000000057 -8.5265128291212022e-14];  % mm
smiData.RigidTransform(22).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(22).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962562];
smiData.RigidTransform(22).ID = "F[Cruceta-5:-:Antebrazo-3]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(23).translation = [274.99999999999994 -20.000000000000018 0];  % mm
smiData.RigidTransform(23).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(23).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(23).ID = "B[Antebrazo-3:-:Cruceta-6]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(24).translation = [-1.1901590823981678e-13 -20.000000000000075 2.1316282072803006e-14];  % mm
smiData.RigidTransform(24).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(24).axis = [-0.57735026918962584 -0.57735026918962573 -0.57735026918962573];
smiData.RigidTransform(24).ID = "F[Antebrazo-3:-:Cruceta-6]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(25).translation = [50 -25 0];  % mm
smiData.RigidTransform(25).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(25).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(25).ID = "B[Plataforma-1:-:Cruceta-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(26).translation = [-25.000000000000004 3.5527136788005009e-15 -8.8817841970012523e-16];  % mm
smiData.RigidTransform(26).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(26).axis = [0.57735026918962584 0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(26).ID = "F[Plataforma-1:-:Cruceta-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(27).translation = [-3.3493649053890211 55.801270189221938 0];  % mm
smiData.RigidTransform(27).angle = 2.4188584057763776;  % rad
smiData.RigidTransform(27).axis = [-0.37796447300922736 -0.6546536707079772 0.65465367070797709];
smiData.RigidTransform(27).ID = "B[Plataforma-1:-:Cruceta-4]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(28).translation = [-25 -3.5527136788005009e-15 2.6645352591003757e-15];  % mm
smiData.RigidTransform(28).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(28).axis = [0.57735026918962584 0.57735026918962584 0.57735026918962562];
smiData.RigidTransform(28).ID = "F[Plataforma-1:-:Cruceta-4]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(29).translation = [-46.650635094610983 -30.801270189221913 0];  % mm
smiData.RigidTransform(29).angle = 1.8234765819369751;  % rad
smiData.RigidTransform(29).axis = [0.7745966692414834 0.44721359549995776 0.44721359549995776];
smiData.RigidTransform(29).ID = "B[Plataforma-1:-:Cruceta-6]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(30).translation = [-25 0 1.7763568394002505e-15];  % mm
smiData.RigidTransform(30).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(30).axis = [0.57735026918962584 0.57735026918962584 0.57735026918962562];
smiData.RigidTransform(30).ID = "F[Plataforma-1:-:Cruceta-6]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(31).translation = [0 0 0];  % mm
smiData.RigidTransform(31).angle = 0;  % rad
smiData.RigidTransform(31).axis = [0 0 0];
smiData.RigidTransform(31).ID = "RootGround[Base-1]";


%============= Solid =============%
%Center of Mass (CoM) %Moments of Inertia (MoI) %Product of Inertia (PoI)

%Initialize the Solid structure array by filling in null values.
smiData.Solid(5).mass = 0.0;
smiData.Solid(5).CoM = [0.0 0.0 0.0];
smiData.Solid(5).MoI = [0.0 0.0 0.0];
smiData.Solid(5).PoI = [0.0 0.0 0.0];
smiData.Solid(5).color = [0.0 0.0 0.0];
smiData.Solid(5).opacity = 0.0;
smiData.Solid(5).ID = "";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(1).mass = 0.012979489506809373;  % kg
smiData.Solid(1).CoM = [0 0 0];  % mm
smiData.Solid(1).MoI = [0.26498542821282095 0.79235547635224457 0.97399026845108994];  % kg*mm^2
smiData.Solid(1).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(1).color = [0.77647058823529413 0.75686274509803919 0.73725490196078436];
smiData.Solid(1).opacity = 1;
smiData.Solid(1).ID = "Cruceta*:*Predeterminado";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(2).mass = 0.15403736974118515;  % kg
smiData.Solid(2).CoM = [0 0 0];  % mm
smiData.Solid(2).MoI = [87.013277787168263 87.013277787168306 169.3037588786502];  % kg*mm^2
smiData.Solid(2).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(2).color = [0.8666666666666667 0.90980392156862744 1];
smiData.Solid(2).opacity = 1;
smiData.Solid(2).ID = "Plataforma*:*Predeterminado";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(3).mass = 0.19579535759046476;  % kg
smiData.Solid(3).CoM = [-23.210840924603279 0 0];  % mm
smiData.Solid(3).MoI = [15.39376688411269 1563.1686242109081 1560.1405942227784];  % kg*mm^2
smiData.Solid(3).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(3).color = [0.8666666666666667 0.90980392156862744 1];
smiData.Solid(3).opacity = 1;
smiData.Solid(3).ID = "Brazo*:*Predeterminado";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(4).mass = 0.085186482721529455;  % kg
smiData.Solid(4).CoM = [0.00029162164031289596 1.2386797561059118e-05 -5.8881998341058637e-06];  % mm
smiData.Solid(4).MoI = [2.4686896849509838 2741.7920691124245 2741.9087593235886];  % kg*mm^2
smiData.Solid(4).PoI = [-3.0051041312981099e-05 -0.0013227359793448693 7.4945253485747293e-05];  % kg*mm^2
smiData.Solid(4).color = [0.8666666666666667 0.90980392156862744 1];
smiData.Solid(4).opacity = 1;
smiData.Solid(4).ID = "Antebrazo*:*Predeterminado";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(5).mass = 6.8956299356533703;  % kg
smiData.Solid(5).CoM = [0 0 25.005973970844071];  % mm
smiData.Solid(5).MoI = [87114.050211754191 87114.050211754191 168552.78611281156];  % kg*mm^2
smiData.Solid(5).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(5).color = [0.8666666666666667 0.90980392156862744 1];
smiData.Solid(5).opacity = 1;
smiData.Solid(5).ID = "Base*:*Predeterminado";


%============= Joint =============%
%X Revolute Primitive (Rx) %Y Revolute Primitive (Ry) %Z Revolute Primitive (Rz)
%X Prismatic Primitive (Px) %Y Prismatic Primitive (Py) %Z Prismatic Primitive (Pz) %Spherical Primitive (S)
%Constant Velocity Primitive (CV) %Lead Screw Primitive (LS)
%Position Target (Pos)

%Initialize the RevoluteJoint structure array by filling in null values.
smiData.RevoluteJoint(15).Rz.Pos = 0.0;
smiData.RevoluteJoint(15).ID = "";

smiData.RevoluteJoint(1).Rz.Pos = 115.33835370231087;  % deg
smiData.RevoluteJoint(1).ID = "[Base-1:-:Brazo-1]";

smiData.RevoluteJoint(2).Rz.Pos = -168.99415754931471;  % deg
smiData.RevoluteJoint(2).ID = "[Brazo-1:-:Cruceta-1]";

smiData.RevoluteJoint(3).Rz.Pos = 25.33835370231089;  % deg
smiData.RevoluteJoint(3).ID = "[Base-1:-:Brazo-2]";

smiData.RevoluteJoint(4).Rz.Pos = -168.99415754931471;  % deg
smiData.RevoluteJoint(4).ID = "[Brazo-2:-:Cruceta-3]";

smiData.RevoluteJoint(5).Rz.Pos = -154.66164629768912;  % deg
smiData.RevoluteJoint(5).ID = "[Base-1:-:Brazo-3]";

smiData.RevoluteJoint(6).Rz.Pos = -168.99415754931471;  % deg
smiData.RevoluteJoint(6).ID = "[Brazo-3:-:Cruceta-5]";

smiData.RevoluteJoint(7).Rz.Pos = 89.999999999999986;  % deg
smiData.RevoluteJoint(7).ID = "[Cruceta-1:-:Antebrazo-1]";

smiData.RevoluteJoint(8).Rz.Pos = -90;  % deg
smiData.RevoluteJoint(8).ID = "[Antebrazo-1:-:Cruceta-2]";

smiData.RevoluteJoint(9).Rz.Pos = 89.999999999999986;  % deg
smiData.RevoluteJoint(9).ID = "[Cruceta-3:-:Antebrazo-2]";

smiData.RevoluteJoint(10).Rz.Pos = -89.999999999999986;  % deg
smiData.RevoluteJoint(10).ID = "[Antebrazo-2:-:Cruceta-4]";

smiData.RevoluteJoint(11).Rz.Pos = 90;  % deg
smiData.RevoluteJoint(11).ID = "[Cruceta-5:-:Antebrazo-3]";

smiData.RevoluteJoint(12).Rz.Pos = -90.000000000000014;  % deg
smiData.RevoluteJoint(12).ID = "[Antebrazo-3:-:Cruceta-6]";

smiData.RevoluteJoint(13).Rz.Pos = -53.655803847003838;  % deg
smiData.RevoluteJoint(13).ID = "[Plataforma-1:-:Cruceta-2]";

%This joint has been chosen as a cut joint. Simscape Multibody treats cut joints as algebraic constraints to solve closed kinematic loops. The imported model does not use the state target data for this joint.
smiData.RevoluteJoint(14).Rz.Pos = -143.65580384700382;  % deg
smiData.RevoluteJoint(14).ID = "[Plataforma-1:-:Cruceta-4]";

%This joint has been chosen as a cut joint. Simscape Multibody treats cut joints as algebraic constraints to solve closed kinematic loops. The imported model does not use the state target data for this joint.
smiData.RevoluteJoint(15).Rz.Pos = 36.344196152996169;  % deg
smiData.RevoluteJoint(15).ID = "[Plataforma-1:-:Cruceta-6]";

