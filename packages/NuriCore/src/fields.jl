# 한 해석의 결과를 다른 해석에 넘기는 장.

"""
    temperature_field(result; time_s=nothing) -> (x -> T)

열 해석의 결과 `result`에서 점 x (m)의 온도 T (K)를 재는 함수를 만든다. `time_s` (s)는 비정상 해석에서 잴 시각이고, 주지 않으면 마지막 시각이다.
온도를 푸는 패키지가 자기 결과 형에 메서드를 더한다. 구조 해석은 이 함수로 열 변형을 넣으므로 두 패키지는 서로를 몰라도 된다.
"""
function temperature_field end
