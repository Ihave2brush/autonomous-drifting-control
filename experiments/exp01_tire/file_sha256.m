function value = file_sha256(filename)
%FILE_SHA256 Fingerprint an artifact without changing it (base MATLAB/JVM).
fid = fopen(filename,'rb');
assert(fid>=0,'Cannot read file for hashing.');
cleanup = onCleanup(@() fclose(fid));
bytes = fread(fid,Inf,'*uint8');
md = java.security.MessageDigest.getInstance('SHA-256');
md.update(bytes);
digest = typecast(md.digest(),'uint8');
value = lower(reshape(dec2hex(digest,2).',1,[]));
end
