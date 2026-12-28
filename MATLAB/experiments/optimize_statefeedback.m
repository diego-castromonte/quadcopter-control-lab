function result = optimize_statefeedback(budget)
% Run main in the MATLAB Command Window, then result = optimize_statefeedback;
% Requires the logged Quadcopter_StateFeedback model and Statistics and
% Machine Learning Toolbox. No model edits or permanent gain overrides.
if nargin==0, budget=20; end
validateattributes(budget,{'numeric'},{'scalar','integer','>=',5});
assert(exist('bayesopt','file')~=0,'Statistics and Machine Learning Toolbox is required.');
cfg=struct;
for key=["A","B","Cr","K","N","A_obs","B_obs","F_min","F_max","F_hover", ...
        "project_root","roll_des","pitch_des","yaw_des","dist_roll","dist_pitch", ...
        "dist_yaw","dist_time","sim_time","zeta","wn"]
    cfg.(key)=evalin('base',char(key));
end
mdl='Quadcopter_StateFeedback';
load_system(mdl);
ref=[cfg.roll_des cfg.pitch_des cfg.yaw_des];
torque=[cfg.dist_roll cfg.dist_pitch cfg.dist_yaw];
assert(all(abs(ref)>1e-6) && any(torque~=0),'Use the nonzero three-axis tracking and torque-step experiment.');
assert(cfg.dist_time>1 && cfg.sim_time>cfg.dist_time+1,'Allow time for tracking and disturbance recovery.');
assert(isequal(size(cfg.K),[4 10]) && isequal(size(cfg.N),[4 3]),'Run main to restore the original K and N.');
folder=fullfile(cfg.project_root,'RESULTS',['tune_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(folder);
oldRng=rng; restore=onCleanup(@()rng(oldRng)); %#ok<NASGU>
rng(27,'twister');
% One common conjugate pair per attitude axis, plus four real poles.
% The observer stays fixed. N is recomputed for each K.
vars=[optimizableVariable('Damping',[0.60 0.98]),...
      optimizableVariable('NaturalFrequency',[4 10]),...
      optimizableVariable('FastPoleMagnitude',[15 32])];
base=table(cfg.zeta,cfg.wn,20,'VariableNames',{'Damping','NaturalFrequency','FastPoleMagnitude'});
[baseScore,baseMetrics]=evaluate(cfg.K,cfg.N,ref,torque);
history=[base table(baseScore,"Original",'VariableNames',{'Score','Status'})];
bestScore=baseScore; bestK=cfg.K; bestN=cfg.N; bestPoint=base; bestMetrics=baseMetrics;
fprintf('Original score %.5f. Lower is better.\n',baseScore);
search=bayesopt(@trial,vars,'MaxObjectiveEvaluations',budget,...
    'IsObjectiveDeterministic',true,'AcquisitionFunctionName','expected-improvement-plus',...
    'UseParallel',false,'PlotFcn',[],'Verbose',0); %#ok<NASGU>
assert(any(history.Status=="OK"),'No valid new trials. Inspect trials.csv in %s',folder);
% Freeze the training winner before evaluating either held-out case.
testRef=[-0.7*ref(1) 0.8*ref(2) -ref(3); ref];
testTorque=[-torque(1) 0 -torque(3); zeros(1,3)];
checks=zeros(2,2); detail=cell(2,2);
for h=1:2
    [checks(h,1),detail{h,1}]=evaluate(cfg.K,cfg.N,testRef(h,:),testTorque(h,:));
    [checks(h,2),detail{h,2}]=evaluate(bestK,bestN,testRef(h,:),testTorque(h,:));
end
scores=table(["Training";"Reversed maneuver";"No disturbance"],...
    [baseScore;checks(:,1)],[bestScore;checks(:,2)],...
    'VariableNames',{'Case','Original','Candidate'});
scores.Improvement_pct=100*(scores.Original-scores.Candidate)./max(scores.Original,eps);
useCandidate=bestScore<baseScore && all(checks(:,2)<=checks(:,1));
result=struct('scores',scores,'trials',history,'candidate',bestPoint,...
    'candidateK',bestK,'candidateN',bestN,'originalMetrics',baseMetrics,...
    'candidateMetrics',bestMetrics,'passed',useCandidate,'folder',folder);
result.K=cfg.K; result.N=cfg.N;
if useCandidate
    result.K=bestK; result.N=bestN;
    disp('Candidate improved training and passed both checks.');
else
    disp('Keeping the original gains. The training winner did not pass the selection rule.');
end
%% Display Optimization Results

disp(scores)
disp(bestPoint)
disp(bestMetrics)

%% Calculate Optimized Poles

zeta_opt = bestPoint.Damping;
wn_opt = bestPoint.NaturalFrequency;
fast_opt = bestPoint.FastPoleMagnitude;

% Dominant poles
p1_opt = -zeta_opt*wn_opt + ...
    1i*wn_opt*sqrt(1-zeta_opt^2);

p2_opt = conj(p1_opt);

% Complete desired pole vector
P_opt = [p1_opt p2_opt ...
         p1_opt p2_opt ...
         p1_opt p2_opt ...
         -fast_opt*ones(1,4)];

%% Store Optimized Poles

result.P_opt = P_opt;
result.lambda_opt = eig(cfg.A-cfg.B*bestK);
result.lambda_selected = eig(cfg.A-cfg.B*result.K);

%% Display Pole Summary

fprintf('\n========== OPTIMIZED POLES ==========\n');

fprintf('Damping Ratio:       %.5f\n',zeta_opt);
fprintf('Natural Frequency:   %.5f rad/s\n',wn_opt);
fprintf('Fast Pole Magnitude: %.5f rad/s\n',fast_opt);

fprintf('\nDominant Poles (3 pairs):\n');
fprintf('%.5f + %.5fj\n',real(p1_opt),imag(p1_opt));
fprintf('%.5f - %.5fj\n',real(p1_opt),imag(p1_opt));

fprintf('\nFast Poles (4 repeated):\n');
fprintf('%.5f\n',-fast_opt);

fprintf('\nActual Closed-Loop Eigenvalues:\n');
disp(result.lambda_opt)
%% Export Pole Locations

Pole_Summary = table(...
    real(P_opt(:)),...
    imag(P_opt(:)),...
    'VariableNames',{'RealPart','ImaginaryPart'});

writetable(Pole_Summary,...
    fullfile(folder,'optimized_poles.csv'));
save(fullfile(folder,'tuning.mat'),'result','cfg','detail','testRef','testTorque');
writetable(scores,fullfile(folder,'scores.csv'));
writetable(baseMetrics,fullfile(folder,'original.csv'));
writetable(bestMetrics,fullfile(folder,'candidate.csv'));
fprintf('Saved results in %s\n',folder);

    function cost=trial(point)
        status="OK";
        try
            z=point.Damping; w=point.NaturalFrequency; a=point.FastPoleMagnitude;
            pole=-z*w+1i*w*sqrt(1-z^2);
            poles=[repmat([pole conj(pole)],1,3) -a*ones(1,4)];
            gain=place(cfg.A,cfg.B,poles);
            closed=cfg.A-cfg.B*gain;
            assert(all(real(eig(closed))<0),'Unstable linear controller.');
            dc=-cfg.Cr*(closed\cfg.B);
            feed=pinv(dc);
            assert(norm(dc*feed-eye(3),'fro')<1e-6,'Invalid tracking gain.');
            [cost,metrics]=evaluate(gain,feed,ref,torque);
            if cost<bestScore
                bestScore=cost; bestK=gain; bestN=feed; bestPoint=point; bestMetrics=metrics;
            end
        catch problem
            cost=1e5;
            status="Rejected: "+string(problem.message);
            fprintf('%s\n',status);
        end
        history=[history;[point table(cost,status,'VariableNames',{'Score','Status'})]];
        writetable(history,fullfile(folder,'trials.csv'));
        fprintf('Trial %d/%d  score %.5f  best %.5f\n',height(history)-1,budget,cost,bestScore);
    end

    function [cost,metrics]=evaluate(gain,feed,target,step)
        job=Simulink.SimulationInput(mdl);
        job=job.setVariable('K',gain);
        job=job.setVariable('N',feed);
        job=job.setModelParameter('MaxStep','0.001','StopTime',num2str(cfg.sim_time,16));
        labels=["roll";"pitch";"yaw"];
        for n=1:3
            job=job.setVariable(char(labels(n)+"_des"),target(n));
            job=job.setVariable(char("dist_"+labels(n)),step(n));
        end
        data=sim(job);
        logs=data.logsout;
        motor=logs.getElement('u_cmd').Values;
        u=squeeze(motor.Data);
        if size(u,1)~=numel(motor.Time), u=u.'; end
        assert(size(u,2)==4 && all(isfinite(u(:))),'Invalid thrust data.');
        assert(min(u(:))>=cfg.F_min-1e-6 && max(u(:))<=cfg.F_max+1e-6,...
            'Requested thrust outside nominal motor limits.');
        effort=sqrt(trapz(motor.Time,mean((u-cfg.F_hover).^2,2))/(motor.Time(end)-motor.Time(1)))/cfg.F_hover;
        values=zeros(3,5);
        for n=1:3
            trace=logs.getElement(char(labels(n))).Values;
            des=logs.getElement(char(labels(n)+"_des")).Values;
            dist=logs.getElement(char("dist_"+labels(n))).Values;
            assert(max(abs(des.Data(:)-target(n)))<1e-7 && abs(dist.Data(end)-step(n))<1e-7,...
                'Logged reference or torque does not match the test.');
            t=trace.Time(:); y=trace.Data(:);
            assert(t(end)>=cfg.sim_time-1e-6 && all(isfinite(y)),'Incomplete simulation.');
            pre=t<cfg.dist_time; post=~pre;
            errorFrac=abs(1-y/target(n));
            peak=max(0,max(y(pre)/target(n))-1);
            last=find(pre & errorFrac>0.02,1,'last');
            settled=0;
            if ~isempty(last)
                settled=t(last+1);
                if settled>=cfg.dist_time, settled=NaN; end
            end
            avg=trapz(t,errorFrac)/(t(end)-t(1));
            values(n,:)=[100*peak settled 100*avg 100*max(errorFrac(post)) 100*errorFrac(end)];
        end
        metrics=array2table(values,'VariableNames',{'Overshoot_pct','Settling_s','MeanAbsError_pct','PostPeakError_pct','FinalError_pct'});
        metrics.Axis=labels;
        metrics.MotorDeviationRMS_N=repmat(effort*cfg.F_hover,3,1);
        settlePenalty=values(:,2);
        settlePenalty(isnan(settlePenalty))=cfg.dist_time+1;
        % Soft targets: 5 percent overshoot and 1 second settling.
        % Equal axis weights, plus a worst-axis penalty and motor effort.
        loss=values(:,3)/10 + max(0,values(:,1)-5)/5 + ...
             max(0,settlePenalty-1) + values(:,4)/10 + values(:,5)/5;
        cost=mean(loss)+0.25*max(loss)+0.5*effort;
        assert(isfinite(cost),'Nonfinite score.');
    end
end
