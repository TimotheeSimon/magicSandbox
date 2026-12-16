function cumSumPwSpec = cumSumPwSpec_psdSs(psdSs, freq)
%UNTITLED2 Summary of this function goes here
%   psdSs: single-sided PSD
%   freq: frequency vector of single-sided PSD
    df              = diff(freq);
    pwSpec          = df.*psdSs(1:end-1,:);
    cumSumPwSpec    = cumsum(pwSpec,1);
end

