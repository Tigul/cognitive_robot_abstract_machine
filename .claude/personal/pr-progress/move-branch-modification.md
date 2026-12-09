PR cram2#1174 (promoted from Tigul#30, closed), plan ra-fetch-upstream / item ros-sync-fixes

Plan
- Upstream review on cram2#1174; discuss the api-break with the sdt code owners

Done
- move_branch moves the connection, one MoveBranchModification; add keeps live connection + placement
- Review on Tigul#30 answered; PlacesConnection removed (393a831697)
- Merged main (9708a4b2be), merge-probe CLEAN against cram2/main 6edc755771; draft #1174 opened
- CI krrood check findings fixed (f4801064fd); `krrood check --since main` clean

Next
- Developer: mark #1174 ready, close cram2#1163 / Tigul#26; label "bug" missing on cram2
